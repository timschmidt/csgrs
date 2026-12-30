//! Direct handoff from retained PCB intent and materialized geometry to `hyperdrc`.
//!
//! Build a [`HyperDrcHandoff`] from the same layout and materialization, then
//! run the selected readiness checks. Inspect omissions separately from check
//! coverage and violations. The handoff and readiness report carry the source
//! predicate policy and certainty. Consult the source report for process intent
//! omitted before image construction and the test plan for fixture limits and
//! probe dimensions.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use csgrs::curve;
use hypercurve::CurveRegion2;
use hyperdrc::authoring_intent::{
    AuthoredComponentEnvelope, AuthoredComponentEnvelopeKind, AuthoredComponentSide,
    AuthoredFunctionalRole, AuthoredFunctionalRoleKind, AuthoredKeepout, AuthoredKeepoutScope,
    AuthoredNetIntent, AuthoredNetKind, AuthoredRoleEndpoint, AuthoredRoutedSlot,
    authored_component_readiness, authored_functional_role_readiness, authored_keepout_readiness,
    authored_routed_slot_readiness,
};
use hyperdrc::checks::{
    NET_IMPEDANCE_TARGET_READINESS_CHECK, minimum_mask_opening, net_constraint_readiness,
    paste_overhang_from_features, silkscreen_board_edge_clearance, silkscreen_min_width,
    silkscreen_overlap, solder_mask_board_edge_clearance, solder_mask_expansion_from_features,
    solder_mask_opening_spacing, stackup_readiness,
};
use hyperdrc::constraint_policy::{
    DifferentialRole, NetClassConfig, StackupConfig, StackupLayerConfig,
    StackupLayerKind as DrcStackupLayerKind,
};
use hyperdrc::kicad::{BoardModel, CopperFeature, CopperKind, DrillFeature};
use hyperdrc::{
    CapabilityProfile, Check, CheckCoverage, CheckRunDisposition, EvidenceContext,
    FindingSourcePosition, FindingSourceSpan, FindingSubject, LayerMetadata, NativeTestAccess,
    NativeTestCoverageMethod, NativeTestCoverageReport, NativeTestRequirement, PcbRegion,
    ReadinessContext, ReadinessRunner, Severity, Violation, default_checks,
    native_testpoint_coverage, opinionated_prototype_profile,
};
use hyperlimit::{PredicateOutcome, Sign};
use hyperphysics::{
    MaterialPropertyGraph, MaterialPropertyKind, MaterialPropertyScope, PropertyResolutionStatus,
    PropertyValue, SourceSpec,
};

use crate::{
    BoardSide, Circuit, DesignForTestIntent, DesignIntent, DrillShape, FunctionalBindingTarget,
    FunctionalRole, FunctionalRoleAssignment, FunctionalRoleTarget, KeepoutScope,
    LandPatternGraphicPrimitive, LayerRole, MaterializedCopperIdentity, NetKind, PcbLayout,
    PcbMaterializationReport, Plating, ProcessLayerRole, QuantityDimension, Real, SemanticTarget,
    SourceSpan, StackupLayerKind, TestCoverageMethod,
};

/// HyperPhysics custom-property key for a dimensionless relative permittivity.
pub const PCB_RELATIVE_PERMITTIVITY_PROPERTY: &str = "pcb-relative-permittivity";

/// HyperPhysics custom-property key for a dimensionless dielectric loss tangent.
pub const PCB_LOSS_TANGENT_PROPERTY: &str = "pcb-loss-tangent";

/// PCB dielectric properties understood at the HyperCircuit/HyperPhysics boundary.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PcbDielectricProperty {
    /// Dimensionless relative permittivity, commonly called Dk.
    RelativePermittivity,
    /// Dimensionless dielectric loss tangent, commonly called Df.
    LossTangent,
}

impl PcbDielectricProperty {
    /// Returns the stable HyperPhysics custom-property key.
    pub const fn key(self) -> &'static str {
        match self {
            Self::RelativePermittivity => PCB_RELATIVE_PERMITTIVITY_PROPERTY,
            Self::LossTangent => PCB_LOSS_TANGENT_PROPERTY,
        }
    }
}

/// Source-attributed HyperPhysics property graphs keyed by retained material handle.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PcbMaterialPropertyLibrary {
    /// Exact handle lookup with deterministic lexical iteration.
    materials: BTreeMap<String, MaterialPropertyGraph>,
}

impl PcbMaterialPropertyLibrary {
    /// Adds or replaces the property graph for one retained stackup material handle.
    pub fn insert(
        &mut self,
        material: impl Into<String>,
        graph: MaterialPropertyGraph,
    ) -> Option<MaterialPropertyGraph> {
        self.materials.insert(material.into(), graph)
    }

    /// Adds a property graph and returns the library for fluent construction.
    pub fn with_material(
        mut self,
        material: impl Into<String>,
        graph: MaterialPropertyGraph,
    ) -> Self {
        self.insert(material, graph);
        self
    }

    /// Returns the source-attributed graph registered for a material handle.
    pub fn get(&self, material: &str) -> Option<&MaterialPropertyGraph> {
        self.materials.get(material)
    }

    /// Iterates material handles and their source-attributed property graphs.
    pub fn iter(&self) -> impl Iterator<Item = (&str, &MaterialPropertyGraph)> {
        self.materials
            .iter()
            .map(|(material, graph)| (material.as_str(), graph))
    }
}

/// Why a HyperPhysics PCB material property could not be certified for HyperDRC.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PcbMaterialPropertyIssue {
    /// No matching value was supplied, including explicit unknowns.
    Unknown,
    /// The property was retained only as an interval.
    Interval,
    /// An authored enclosure has a certified lower bound above its upper bound.
    InvalidInterval,
    /// Numeric assertions have different unit labels, states, or conditions.
    IncompatibleScope,
    /// A required strict scalar comparison stopped without an ordering.
    Undecided {
        /// Refinement requested by Hyperlimit.
        needed: hyperlimit::RefinementNeed,
        /// Last predicate stage reached.
        stage: hyperlimit::Escalation,
    },
    /// Source assertions conflict.
    Conflict,
    /// The only usable-looking value was an explicitly external proposal.
    ExternalProposal,
    /// The resolved numeric value uses a unit other than the dimensionless label `1`.
    NonDimensionlessUnit,
    /// Relative permittivity was proved zero or negative.
    NonPositive,
    /// Loss tangent was proved negative.
    Negative,
}

/// Exact, source-attributed dielectric values resolved for one physical layer.
#[derive(Clone, Debug, PartialEq)]
pub struct DrcDielectricMaterialEvidence {
    /// Retained physical stackup layer.
    pub layer: String,
    /// Retained HyperPhysics material handle.
    pub material: String,
    /// Unit and measurement conditions shared by both exact values for this layer.
    pub scope: MaterialPropertyScope,
    /// Exact dimensionless relative permittivity.
    pub relative_permittivity: Real,
    /// All sources considered for relative permittivity, including unknowns and proposals.
    pub relative_permittivity_sources: Vec<SourceSpec>,
    /// Exact dimensionless dielectric loss tangent.
    pub loss_tangent: Real,
    /// All sources considered for loss tangent, including unknowns and proposals.
    pub loss_tangent_sources: Vec<SourceSpec>,
}

/// Explicitly retained information that the current `hyperdrc` model cannot carry.
#[derive(Clone, Debug, PartialEq)]
pub enum DrcHandoffOmission {
    /// A class graph edited after validation could not be resolved. Differential
    /// pair rules remain available independently of the omitted class list.
    NetClassResolution(
        /// Missing parent, cycle or duplicate reported by the layout resolver.
        crate::NetClassResolutionError,
    ),
    /// A test access claim lacked the evidence needed for board-space projection.
    TestAccess(
        /// Access identity and failed local check, including any refinement request.
        crate::TestIntentIssue,
    ),
    /// The DRC drill and slot carriers use a plating boolean. A false placeholder
    /// must be interpreted together with this release-blocking omission.
    UnspecifiedDrillPlating(
        /// Source of the round hole or routed slot whose plating was unspecified.
        String,
    ),
    /// A requested copper union is unavailable or inconsistent with the source inventory.
    BlockedLayerUnion {
        /// Routing layer number, independent of the conductor’s stackup position.
        layer: u16,
        /// Union failure or inventory diagnostic.
        blocker: crate::LayerImageError,
    },
    /// A requested mask, paste or legend union is unavailable or inconsistent.
    BlockedProcessLayer {
        /// Side and process lacking a complete, source-backed image.
        role: ProcessLayerRole,
        /// Union failure or inventory diagnostic.
        blocker: crate::LayerImageError,
    },
    /// Authored keepout could not become a certified profile.
    InvalidKeepoutGeometry(
        /// Identifier of the keepout with an empty profile.
        String,
    ),
    /// A courtyard primitive cannot currently become a closed placement envelope.
    UnsupportedCourtyardGraphic {
        /// Component that owns this courtyard.
        instance: String,
        /// Nonpolygonal primitive excluded from envelope construction.
        graphic: String,
    },
    /// A courtyard or body polygon produced an empty placement envelope.
    InvalidComponentEnvelope(
        /// Qualified label of the empty polygon.
        String,
    ),
    /// A keepout or placement envelope failed construction with a retained cause.
    ProfileConstruction {
        /// Qualified keepout, courtyard or component body name.
        source: String,
        /// Original table, polygon or courtyard union error, including undecided predicates.
        error: csgrs::errors::ValidationError,
    },
    /// A placed component has neither a usable courtyard nor a body envelope.
    MissingComponentEnvelope(
        /// Placed instance with no usable envelope.
        String,
    ),
    /// An impedance-controlled stackup has no dielectric layer to characterize.
    MissingDielectricLayer,
    /// An impedance-controlled dielectric layer has no retained material handle.
    MissingDielectricMaterial {
        /// Dielectric layer without a material reference.
        layer: String,
    },
    /// A PCB material property could not be certified from its HyperPhysics graph.
    UnresolvedDielectricProperty {
        /// Stackup layer requesting the property.
        layer: String,
        /// Authored material handle used for lookup.
        material: String,
        /// Scalar missing from this layer’s measurement pair.
        property: PcbDielectricProperty,
        /// Resolution failure or domain check that prevented admission.
        issue: PcbMaterialPropertyIssue,
    },
    /// The two dielectric properties for one layer were measured under different conditions or states.
    IncompatibleDielectricMeasurements {
        /// Stackup layer whose measurement pair was refused.
        layer: String,
        /// Material handle used for both queries.
        material: String,
        /// Published relative-permittivity measurement.
        relative_permittivity: Box<MaterialPropertyScope>,
        /// Published loss-tangent measurement.
        loss_tangent: Box<MaterialPropertyScope>,
    },
    /// Individually valid layer measurements have different declared test conditions.
    IncompatibleDielectricLayerConditions {
        /// First layer and first differently conditioned layer, in stackup order.
        /// Their full measurements are retained in the handoff's per-layer evidence.
        layers: [String; 2],
    },
    /// A strict comparison could not establish one board-wide value for the reported materials.
    UndecidedDielectricHomogeneity {
        /// Quantity compared across the dielectric layers.
        property: PcbDielectricProperty,
        /// Material handles of the two measurements whose equality was undecided.
        materials: [String; 2],
        /// Refinement requested by Hyperlimit.
        needed: hyperlimit::RefinementNeed,
        /// Last stage reached by the comparison.
        stage: hyperlimit::Escalation,
    },
    /// HyperDRC currently accepts one board-wide value, but resolved layers differ.
    HeterogeneousDielectricProperty {
        /// Property for which at least two exact values differ.
        property: PcbDielectricProperty,
        /// Sorted distinct material handles compared for this property.
        materials: Vec<String>,
    },
}

/// One mask, paste or legend image handed directly to HyperDRC.
#[derive(Clone, Debug)]
pub struct DrcProcessLayer {
    /// Side/process role.
    pub role: ProcessLayerRole,
    /// Stable source label used in findings.
    pub name: String,
    /// Exact-aware union image.
    pub region: PcbRegion,
}

/// One copper-layer union used for process-to-copper checks.
#[derive(Clone, Debug)]
pub struct DrcCopperLayerImage {
    /// Retained routing layer.
    pub layer: hyperpath::TraceLayer,
    /// Stable layer name used in findings.
    pub name: String,
    /// Exact-aware union image.
    pub region: PcbRegion,
}

/// Typed `hyperdrc` inputs plus an audit of non-representable retained intent.
#[derive(Clone, Debug)]
pub struct HyperDrcHandoff {
    /// Policy selected when constructing the source geometry.
    pub predicate_policy: hyperlimit::PredicatePolicy,
    /// Weakest predicate result consumed during materialization. Subsequent
    /// readiness checks cannot upgrade this inherited qualification.
    pub predicate_certainty: csgrs::GeometryCertainty,
    /// Source-addressable geometry in hyperdrc's stable parsed-board model.
    pub board: BoardModel,
    /// Physical stackup readiness input.
    pub stackup: StackupConfig,
    /// Net-class readiness inputs.
    pub net_classes: Vec<NetClassConfig>,
    /// Successful per-layer HyperPhysics dielectric resolutions and their sources.
    pub dielectric_material_evidence: Vec<DrcDielectricMaterialEvidence>,
    /// Available copper unions for process checks, including an exact empty
    /// cover for a bare surface when layer aggregation was requested. Use the
    /// stackup for physical order. A standalone aggregate without source
    /// features supports diagnostics only.
    pub copper_layers: Vec<DrcCopperLayerImage>,
    /// Populated mask, paste and legend roles, including those whose unions
    /// were disabled or failed. Preserve this set when filtering images.
    pub required_process_layers: BTreeSet<ProcessLayerRole>,
    /// Available process unions. An aggregate supplied without a source
    /// inventory may yield diagnostic findings but cannot certify coverage.
    pub process_layers: Vec<DrcProcessLayer>,
    /// Source-addressable authored keepouts retained beyond parsed-board formats.
    pub authored_keepouts: Vec<AuthoredKeepout>,
    /// Exact routed-slot fabrication intent retained beyond circular drill tables.
    pub authored_slots: Vec<AuthoredRoutedSlot>,
    /// Every placed logical component expected by readiness coverage.
    pub expected_component_sources: Vec<String>,
    /// Side-aware placed courtyard/body envelopes.
    pub authored_components: Vec<AuthoredComponentEnvelope>,
    /// Refined electrical net semantics supplied by native authoring.
    pub authored_nets: Vec<AuthoredNetIntent>,
    /// Authoritative component/subcircuit functional roles and physical endpoints.
    pub authored_roles: Vec<AuthoredFunctionalRole>,
    /// Release-facing test requirements evaluated by HyperDRC.
    pub test_requirements: Vec<NativeTestRequirement>,
    /// Authored claims followed by generated scan claims. If a generated ID
    /// is already in use, prefix a serial number until the name is unique.
    pub test_access: Vec<NativeTestAccess>,
    /// Retained conversion limitations.
    pub omissions: Vec<DrcHandoffOmission>,
}

/// How analytical target-impedance findings participate in release readiness.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ImpedanceTargetPolicy {
    /// Preserve HyperDRC findings as non-blocking analytical review warnings.
    Advisory,
    /// Promote target mismatch or unsupported analytical applicability to an error.
    ReleaseBlocking,
}

/// Thresholds for direct native-authoring readiness checks.
#[derive(Clone, Debug, PartialEq)]
pub struct DrcReadinessPolicy {
    /// Named, versioned manufacturing capability used by authoritative checks.
    pub capability_profile: CapabilityProfile,
    /// Fallback cutter width when the capability profile omits a slot minimum.
    pub minimum_route_width: Real,
    /// Minimum keepout/copper intersection area emitted in reports.
    pub minimum_keepout_report_area: Real,
    /// Minimum component-envelope intersection area emitted in reports.
    pub minimum_component_report_area: Real,
    /// Minimum mask-opening dimension.
    pub minimum_mask_opening: Real,
    /// Fallback spacing when the profile omits a minimum mask dam.
    pub minimum_mask_spacing: Real,
    /// Largest permitted mask expansion beyond copper.
    pub maximum_mask_expansion: Real,
    /// Paste allowed beyond the corresponding surface copper image.
    pub paste_overhang_tolerance: Real,
    /// Fallback stroke width when the profile omits a minimum legend width.
    pub minimum_silkscreen_width: Real,
    /// Legend and mask edge clearance when the profile omits copper-to-edge clearance.
    pub process_board_edge_clearance: Real,
    /// Minimum process-layer intersection area emitted in findings.
    pub minimum_process_report_area: Real,
    /// Optional selected copper layer names; empty means every layer.
    pub selected_layers: Vec<String>,
    /// Release disposition for HyperDRC's stable target-impedance check family.
    pub impedance_target_policy: ImpedanceTargetPolicy,
}

impl Default for DrcReadinessPolicy {
    /// Use the prototype profile, all layers, zero area cutoffs, zero paste tolerance and
    /// release-blocking impedance findings. The mask expansion allowance is one fifth.
    fn default() -> Self {
        let capability_profile = opinionated_prototype_profile();
        Self {
            minimum_route_width: capability_profile
                .drilling
                .minimum_routed_slot
                .clone()
                .expect("built-in prototype profile has a routed-slot limit"),
            minimum_keepout_report_area: Real::zero(),
            minimum_component_report_area: Real::zero(),
            minimum_mask_opening: Real::zero(),
            minimum_mask_spacing: capability_profile
                .imaging
                .minimum_mask_dam
                .clone()
                .expect("built-in prototype profile has a mask-dam limit"),
            maximum_mask_expansion: (Real::one() / Real::from(5))
                .expect("nonzero exact denominator"),
            paste_overhang_tolerance: Real::zero(),
            minimum_silkscreen_width: capability_profile
                .imaging
                .minimum_legend_width
                .clone()
                .expect("built-in prototype profile has a legend-width limit"),
            process_board_edge_clearance: capability_profile
                .imaging
                .minimum_copper_to_edge
                .clone()
                .expect("built-in prototype profile has an edge-clearance limit"),
            minimum_process_report_area: Real::zero(),
            selected_layers: Vec::new(),
            impedance_target_policy: ImpedanceTargetPolicy::ReleaseBlocking,
            capability_profile,
        }
    }
}

/// Failure before native checks can start. No coverage or violations have
/// been published. Fix the selected profile or retry a denied work scope.
#[derive(Clone, Debug)]
pub enum DrcReadinessError {
    /// The selected profile failed admission under the HyperDRC policy.
    Profile(
        /// Original field, comparison or resource failure.
        hyperdrc::CapabilityProfileError,
    ),
    /// The admitted profile could not be encoded for evidence binding.
    Digest(
        /// Serialization error shared by clones of this diagnostic.
        std::sync::Arc<serde_json::Error>,
    ),
}

impl PartialEq for DrcReadinessError {
    /// Compare profile diagnostics by value and codec failures by category,
    /// location and diagnostic text, independent of allocation identity.
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Profile(a), Self::Profile(b)) => a == b,
            (Self::Digest(a), Self::Digest(b)) => {
                a.classify() == b.classify()
                    && a.line() == b.line()
                    && a.column() == b.column()
                    && a.to_string() == b.to_string()
            }
            _ => false,
        }
    }
}

impl std::fmt::Display for DrcReadinessError {
    /// Include the failed profile stage and original diagnostic.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Profile(error) => write!(f, "capability profile admission failed: {error}"),
            Self::Digest(error) => write!(f, "capability profile encoding failed: {error}"),
        }
    }
}

impl std::error::Error for DrcReadinessError {
    /// Keep field-level failures and the native JSON error available for inspection.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Profile(error) => Some(error),
            Self::Digest(error) => Some(error.as_ref()),
        }
    }
}

/// HyperDRC findings produced directly from a native hypercircuit handoff.
#[derive(Debug)]
pub struct HyperDrcReadinessReport {
    /// Policy selected when constructing the source geometry.
    pub predicate_policy: hyperlimit::PredicatePolicy,
    /// Weakest predicate result consumed during materialization. Subsequent
    /// readiness checks cannot upgrade this inherited qualification.
    pub predicate_certainty: csgrs::GeometryCertainty,
    /// Source-addressable active findings from stackup, net and authoring checks.
    pub violations: Vec<Violation>,
    /// Disposition of each selected check in execution order.
    pub coverage: CheckCoverage,
    /// Requirement-by-requirement DFT disposition without conflating access and fault coverage.
    pub test_coverage: NativeTestCoverageReport,
    /// Selected manufacturing capability identity.
    pub capability_profile_id: String,
    /// Selected manufacturing capability revision.
    pub capability_profile_revision: String,
    /// Digest of the exact canonical capability bytes.
    pub capability_profile_digest: String,
    /// Target-impedance disposition applied to the returned findings.
    pub impedance_target_policy: ImpedanceTargetPolicy,
    /// Number of HyperDRC target-impedance warnings promoted to release errors.
    pub promoted_impedance_findings: usize,
}

/// Native readiness binds the capability profile before packaging. The
/// unsigned release digest depends on the findings and cannot be an input.
pub(crate) fn finding_context(profile_digest: &str) -> EvidenceContext {
    EvidenceContext {
        release_digest: None,
        policy_digest: Some(profile_digest.to_owned()),
    }
}

impl HyperDrcReadinessReport {
    /// Require both zero error findings and zero blocking coverage records.
    /// The caller still needs to inspect handoff omissions, the selected
    /// registry and inherited [certainty](Self::predicate_certainty).
    /// A clean result concerns the represented geometry only.
    pub fn is_release_clean(&self) -> bool {
        self.coverage.blocking_count() == 0
            && !self
                .violations
                .iter()
                .any(|violation| violation.severity() == Severity::Error)
    }
}

/// Preserve image order and report failed unions or inventory mismatches.
/// Feature-only mode deliberately produces no images. With no source
/// inventory, keep a unique, unblocked aggregate for diagnostic comparisons
/// while retaining its mismatch as a blocking omission.
fn handoff_images<'a, K: Copy + Ord>(
    aggregated: bool,
    no_sources: bool,
    inventory: impl FnOnce() -> BTreeMap<K, crate::LayerImageError>,
    images: impl Iterator<
        Item = (
            K,
            Option<&'a CurveRegion2>,
            Option<&'a crate::LayerImageError>,
        ),
    > + Clone,
    mut omit: impl FnMut(K, crate::LayerImageError),
) -> impl Iterator<Item = (K, &'a CurveRegion2)> {
    let mut issues = if aggregated || images.clone().next().is_some() {
        inventory()
    } else {
        BTreeMap::new()
    };
    let mut standalone = BTreeMap::new();
    for (key, profile, blocker) in images.clone() {
        if let Some(reason) = blocker {
            issues.insert(key, reason.to_owned());
        } else if profile.is_none() {
            issues
                .entry(key)
                .or_insert(crate::LayerImageError::MissingUnion);
        }
        if no_sources {
            standalone
                .entry(key)
                .and_modify(|unique| *unique = false)
                .or_insert(true);
        }
    }
    for (&key, reason) in &issues {
        omit(key, reason.clone());
    }
    images.filter_map(move |(key, profile, blocker)| {
        if !aggregated
            || blocker.is_some()
            || (issues.contains_key(&key) && standalone.get(&key) != Some(&true))
        {
            return None;
        }
        Some((key, profile?))
    })
}

impl HyperDrcHandoff {
    /// Converts materialized geometry and its authoritative layout into DRC inputs.
    pub fn from_materialization(
        layout: &PcbLayout,
        materialized: &PcbMaterializationReport,
    ) -> Self {
        Self::from_materialization_with_materials(
            layout,
            materialized,
            &PcbMaterialPropertyLibrary::default(),
        )
    }

    /// Converts materialized geometry while resolving PCB dielectric properties
    /// from source-attributed HyperPhysics graphs. Inspect [`Self::omissions`]
    /// for unresolved class inheritance, unspecified plating and failed profiles.
    /// Empty copper selections still undergo polygon admission and add no rule.
    ///
    /// Feature-only materialization intentionally omits aggregates. Track
    /// populated process roles even then so that checks requiring those
    /// images record uncertainty. Requested images must match source counts.
    /// This checks inventory consistency, not geometric equivalence. Supply
    /// the original report and layout together without editing either.
    pub fn from_materialization_with_materials(
        layout: &PcbLayout,
        materialized: &PcbMaterializationReport,
        materials: &PcbMaterialPropertyLibrary,
    ) -> Self {
        let copper = materialized
            .copper_features
            .iter()
            .map(|feature| CopperFeature {
                layer: routing_layer_name(layout, feature.layer.0),
                net: feature.net.as_ref().map(|net| net.as_str().to_owned()),
                kind: match feature.kind {
                    crate::CopperFeatureKind::Pad => CopperKind::Pad,
                    crate::CopperFeatureKind::Route => CopperKind::Segment,
                    crate::CopperFeatureKind::Via => CopperKind::Via,
                    crate::CopperFeatureKind::Zone => CopperKind::Zone,
                    crate::CopperFeatureKind::Artwork => CopperKind::Artwork,
                },
                region: PcbRegion::new(
                    feature.profile.clone(),
                    Some(LayerMetadata {
                        name: feature.source.clone(),
                    }),
                ),
                location: [feature.anchor.x.clone(), feature.anchor.y.clone()],
            })
            .collect();

        let mut omissions = Vec::new();
        let mut drills = Vec::new();
        let mut authored_slots = Vec::new();
        for drill in &materialized.drills {
            let plated = match drill.plating {
                Plating::Plated => true,
                Plating::NonPlated => false,
                Plating::Unspecified => {
                    omissions.push(DrcHandoffOmission::UnspecifiedDrillPlating(
                        drill.source.clone(),
                    ));
                    false
                }
            };
            let diameter = match &drill.shape {
                DrillShape::Round { diameter } => diameter.clone(),
                DrillShape::Slot { start, end, width } => {
                    authored_slots.push(AuthoredRoutedSlot {
                        source: drill.source.clone(),
                        start: [start.x.clone(), start.y.clone()],
                        end: [end.x.clone(), end.y.clone()],
                        width: width.clone(),
                        plated,
                    });
                    continue;
                }
            };
            drills.push(DrillFeature {
                location: [drill.center.x.clone(), drill.center.y.clone()],
                diameter,
                net: materialized
                    .copper_features
                    .iter()
                    .find(|feature| feature.source == drill.source)
                    .and_then(|feature| feature.net.as_ref())
                    .map(|net| net.as_str().to_owned()),
                plated,
            });
        }

        let mut copper_layers = handoff_images(
            materialized.layer_images_aggregated,
            materialized.copper_features.is_empty(),
            || materialized.copper_image_issues(),
            materialized
                .copper_layers
                .iter()
                .map(|i| (i.layer, i.copper.as_ref(), i.blocker.as_ref())),
            |layer, blocker| {
                omissions.push(DrcHandoffOmission::BlockedLayerUnion {
                    layer: layer.0,
                    blocker,
                })
            },
        )
        .map(|(layer, copper)| {
            let name = routing_layer_name(layout, layer.0);
            DrcCopperLayerImage {
                layer,
                region: PcbRegion::new(copper.clone(), Some(LayerMetadata { name: name.clone() })),
                name,
            }
        })
        .collect::<Vec<_>>();
        // Materialization emits unions only for populated layers. Supply an
        // exact empty cover for a genuinely bare surface. A failed union or a
        // missing image for a populated layer cannot establish emptiness.
        if materialized.layer_images_aggregated {
            let mut conductors =
                layout
                    .stackup
                    .layers
                    .iter()
                    .filter_map(|layer| match layer.kind {
                        StackupLayerKind::Conductor(id) => Some((id, &layer.name)),
                        _ => None,
                    });
            let front = conductors.next();
            let back = conductors.next_back();
            for (layer, name) in front.into_iter().chain(back) {
                if !materialized
                    .copper_layers
                    .iter()
                    .any(|image| image.layer == layer)
                    && !materialized
                        .copper_features
                        .iter()
                        .any(|feature| feature.layer == layer)
                {
                    copper_layers.push(DrcCopperLayerImage {
                        layer,
                        name: name.clone(),
                        region: PcbRegion::new(
                            CurveRegion2::empty(),
                            Some(LayerMetadata { name: name.clone() }),
                        ),
                    });
                }
            }
        }
        let required_process_layers = materialized
            .process_features
            .iter()
            .map(|feature| feature.role)
            .chain(materialized.process_layers.iter().map(|image| image.role))
            .collect();
        let process_layers = handoff_images(
            materialized.layer_images_aggregated,
            materialized.process_features.is_empty(),
            || materialized.process_image_issues(),
            materialized
                .process_layers
                .iter()
                .map(|i| (i.role, i.image.as_ref(), i.blocker.as_ref())),
            |role, blocker| {
                omissions.push(DrcHandoffOmission::BlockedProcessLayer { role, blocker })
            },
        )
        .map(|(role, profile)| {
            let name = process_role_name(role).to_owned();
            DrcProcessLayer {
                role,
                region: PcbRegion::new(profile.clone(), Some(LayerMetadata { name: name.clone() })),
                name,
            }
        })
        .collect();
        let authored_keepouts = layout
            .keepouts
            .iter()
            .filter_map(|keepout| {
                let profile = match strict_polygon(&keepout.boundary, |point| {
                    [point.x.clone(), point.y.clone()]
                }) {
                    Ok(profile) => profile,
                    Err(error) => {
                        omissions.push(DrcHandoffOmission::ProfileConstruction {
                            source: format!("keepout:{}", keepout.id.as_str()),
                            error,
                        });
                        return None;
                    }
                };
                if profile.is_empty() {
                    omissions.push(DrcHandoffOmission::InvalidKeepoutGeometry(
                        keepout.id.as_str().to_owned(),
                    ));
                    return None;
                }
                // The native DRC copper wildcard uses an empty list. The layout
                // has an explicit selection, so validate the polygon but send no rule.
                if keepout.scope.is_empty() {
                    return None;
                }
                let scope = match &keepout.scope {
                    KeepoutScope::All => AuthoredKeepoutScope::All,
                    KeepoutScope::Copper(layers) => AuthoredKeepoutScope::Copper(
                        layers
                            .iter()
                            .map(|layer| routing_layer_name(layout, layer.0))
                            .collect(),
                    ),
                    KeepoutScope::Vias => AuthoredKeepoutScope::Vias,
                    KeepoutScope::Components => AuthoredKeepoutScope::Components,
                };
                Some(AuthoredKeepout {
                    source: keepout.id.as_str().to_owned(),
                    region: PcbRegion::new(
                        profile,
                        Some(LayerMetadata {
                            name: format!("keepout:{}", keepout.id.as_str()),
                        }),
                    ),
                    scope,
                })
            })
            .collect();
        let expected_component_sources = layout
            .placements
            .iter()
            .map(|placement| placement.instance.as_str().to_owned())
            .collect::<Vec<_>>();
        let authored_components = layout
            .placements
            .iter()
            .filter_map(|placement| component_envelope(layout, placement, &mut omissions))
            .collect::<Vec<_>>();

        let resolved_net_classes = layout.rules.resolve_net_classes().unwrap_or_else(|error| {
            omissions.push(DrcHandoffOmission::NetClassResolution(error));
            Vec::new()
        });
        let mut net_classes = resolved_net_classes
            .iter()
            .map(|class| {
                let style = class
                    .preferred_via_style
                    .as_ref()
                    .and_then(|id| layout.rules.via_styles.iter().find(|style| style.id == *id));
                NetClassConfig {
                    name: class.id.as_str().to_owned(),
                    nets: class
                        .nets
                        .iter()
                        .map(|net| net.as_str().to_owned())
                        .collect(),
                    min_width: class.min_trace_width.clone(),
                    min_clearance: class.min_clearance.clone(),
                    max_via_count: class.max_via_count,
                    preferred_via_land_diameter: class
                        .preferred_via_land_diameter
                        .clone()
                        .or_else(|| style.map(|style| style.land_diameter.clone())),
                    preferred_via_drill_diameter: class
                        .preferred_via_drill_diameter
                        .clone()
                        .or_else(|| style.map(|style| style.drill_diameter.clone())),
                    preferred_via_style: class
                        .preferred_via_style
                        .as_ref()
                        .map(|style| style.as_str().to_owned()),
                    max_length: class.max_length.clone(),
                    requires_reference_plane: Some(class.requires_reference_plane),
                    requires_impedance_control: Some(class.target_impedance_ohms.is_some()),
                    target_impedance_ohms: class.target_impedance_ohms.clone(),
                    impedance_tolerance_ohms: class.impedance_tolerance_ohms.clone(),
                    ..NetClassConfig::default()
                }
            })
            .collect::<Vec<_>>();
        for pair in &layout.rules.differential_pairs {
            for (net, role, suffix) in [
                (&pair.positive, DifferentialRole::Positive, "positive"),
                (&pair.negative, DifferentialRole::Negative, "negative"),
            ] {
                net_classes.push(NetClassConfig {
                    name: format!("differential:{}:{suffix}", pair.id.as_str()),
                    nets: vec![net.as_str().to_owned()],
                    differential_pair: Some(pair.id.as_str().to_owned()),
                    differential_role: Some(role),
                    max_pair_spacing: Some(pair.spacing.clone()),
                    max_pair_skew: pair.max_skew.clone(),
                    requires_impedance_control: Some(pair.target_impedance_ohms.is_some()),
                    target_impedance_ohms: pair.target_impedance_ohms.clone(),
                    impedance_tolerance_ohms: pair.impedance_tolerance_ohms.clone(),
                    ..NetClassConfig::default()
                });
            }
        }

        let mut dielectric_material_evidence = Vec::new();
        let stackup = stackup_config(
            layout,
            materials,
            &mut omissions,
            &mut dielectric_material_evidence,
        );
        Self {
            predicate_policy: materialized.predicate_policy,
            predicate_certainty: materialized.predicate_certainty,
            required_process_layers,
            board: BoardModel {
                source: layout.id.as_str().to_owned(),
                copper,
                drills,
                board_outline: Some(PcbRegion::new(
                    materialized.substrate.clone(),
                    Some(LayerMetadata {
                        name: "board-outline".into(),
                    }),
                )),
                panel_features: None,
            },
            stackup,
            net_classes,
            dielectric_material_evidence,
            copper_layers,
            process_layers,
            authored_keepouts,
            authored_slots,
            expected_component_sources,
            authored_components,
            authored_nets: Vec::new(),
            authored_roles: Vec::new(),
            test_requirements: Vec::new(),
            test_access: Vec::new(),
            omissions,
        }
    }

    /// Converts a flat native design and attaches source-addressable authored
    /// net kinds and functional-role placement evidence.
    ///
    /// Hierarchical callers should first use `CircuitLibrary::flatten_with_intent`
    /// and compose layout identities against the returned scope maps.
    pub fn from_materialization_with_intent(
        layout: &PcbLayout,
        materialized: &PcbMaterializationReport,
        circuit: &Circuit,
        intent: &DesignIntent,
    ) -> Self {
        Self::from_materialization_with_context(
            layout,
            materialized,
            circuit,
            &PcbMaterialPropertyLibrary::default(),
            Some(intent),
            None,
        )
    }

    /// Project the materialized board, material evidence and optional authored intent
    /// into the checks understood by HyperDRC. Test requirements and claims share
    /// qualified target IDs. This direct constructor assumes a millimetre board.
    /// It converts physical points into native axes and withholds locations
    /// when local validation fails. Probe dimensions and fixture constraints
    /// remain in the test plan. The release workflow uses the board unit from
    /// the fabrication options instead of the millimetre default.
    pub fn from_materialization_with_context(
        layout: &PcbLayout,
        materialized: &PcbMaterializationReport,
        circuit: &Circuit,
        materials: &PcbMaterialPropertyLibrary,
        intent: Option<&DesignIntent>,
        test_intent: Option<&DesignForTestIntent>,
    ) -> Self {
        Self::project_board(
            layout,
            materialized,
            circuit,
            materials,
            intent,
            test_intent,
            crate::FabricationLengthUnit::Millimeter,
        )
    }

    /// Attach authored roles and claims in the units of the materialized board.
    /// Raw layout geometry already uses these units. Only framed access needs scaling.
    pub(crate) fn project_board(
        layout: &PcbLayout,
        materialized: &PcbMaterializationReport,
        circuit: &Circuit,
        materials: &PcbMaterialPropertyLibrary,
        intent: Option<&DesignIntent>,
        test_intent: Option<&DesignForTestIntent>,
        unit: crate::FabricationLengthUnit,
    ) -> Self {
        let mut handoff =
            Self::from_materialization_with_materials(layout, materialized, materials);
        if let Some(intent) = intent {
            handoff.authored_nets = intent
                .nets
                .iter()
                .filter(|net| net.circuit == circuit.id)
                .map(|net| AuthoredNetIntent {
                    net: net.net.as_str().to_owned(),
                    kind: authored_net_kind(&net.kind),
                    nominal_voltage: net.nominal_value.as_ref().and_then(|value| {
                        (value.dimension == QuantityDimension::Voltage).then(|| value.value.clone())
                    }),
                    subject: finding_subject(
                        "net",
                        net.net.as_str(),
                        intent,
                        &SemanticTarget::Net {
                            circuit: net.circuit.clone(),
                            net: net.net.clone(),
                        },
                    ),
                })
                .collect();
            handoff.authored_roles = intent
                .roles
                .iter()
                .filter_map(|assignment| {
                    authored_functional_role(circuit, materialized, intent, assignment)
                })
                .collect();
        }
        if let Some(test_intent) = test_intent {
            handoff.test_requirements = test_intent
                .requirements
                .iter()
                .map(|requirement| NativeTestRequirement {
                    id: requirement.id.clone(),
                    target: requirement.target.stable_id(),
                    subject: FindingSubject {
                        kind: "test-requirement".into(),
                        id: requirement.id.clone(),
                        source: requirement.source.as_ref().map(finding_source_span),
                    },
                    accepted_methods: requirement
                        .accepted_methods
                        .iter()
                        .map(native_test_method)
                        .collect(),
                })
                .collect();
            let board_unit = unit.millimeter_factor();
            let mut test_access = Vec::with_capacity(test_intent.access.len());
            let mut claim_ids = BTreeSet::new();
            for access in &test_intent.access {
                let before = handoff.omissions.len();
                handoff.omissions.extend(
                    access
                        .validation_issues()
                        .map(DrcHandoffOmission::TestAccess),
                );
                let locations = if before == handoff.omissions.len()
                    && matches!(access.method, TestCoverageMethod::PhysicalAccess)
                {
                    let scale = (access.frame.unit.millimeter_factor() / &board_unit)
                        .expect("board length units are positive constants");
                    access.board_position(&scale).into_iter().collect()
                } else {
                    Vec::new()
                };
                claim_ids.insert(access.id.clone());
                test_access.push(NativeTestAccess {
                    id: access.id.clone(),
                    target: access.target.stable_id(),
                    method: native_test_method(&access.method),
                    locations,
                    subject: Some(FindingSubject {
                        kind: "test-access".into(),
                        id: access.id.clone(),
                        source: None,
                    }),
                });
            }
            // Authored names are unrestricted. Keep every existing ID and qualify
            // only collisions, including repeated targets in a single scan chain.
            let mut ordinal = 0_usize;
            for chain in &test_intent.boundary_scan_chains {
                for target in &chain.covered_targets {
                    let target = target.stable_id();
                    let base = format!(
                        "boundary-scan:{}/{target}",
                        crate::identity::identity_segment(&chain.id)
                    );
                    let mut id = base.clone();
                    while !claim_ids.insert(id.clone()) {
                        ordinal += 1;
                        id = format!("{ordinal}:{base}");
                    }
                    test_access.push(NativeTestAccess {
                        id,
                        target,
                        method: NativeTestCoverageMethod::BoundaryScan(chain.id.clone()),
                        locations: Vec::new(),
                        subject: Some(FindingSubject {
                            kind: "boundary-scan-chain".into(),
                            id: chain.id.clone(),
                            source: None,
                        }),
                    });
                }
            }
            handoff.test_access = test_access;
        }
        handoff
    }

    /// Run the default registry after admitting and digesting the selected
    /// profile. An admission or encoding failure returns [`DrcReadinessError`].
    /// Inspect a successful report for findings and missing coverage.
    pub fn run_readiness(
        &self,
        policy: &DrcReadinessPolicy,
    ) -> Result<HyperDrcReadinessReport, DrcReadinessError> {
        self.run_readiness_selected(policy, default_checks().iter().copied())
    }

    /// Runs an explicit subset of the shared HyperDRC registry.
    ///
    /// This is primarily useful for profiling and fault isolation. Production
    /// release code should normally use [`Self::run_readiness`], which always
    /// selects the complete default registry. Unimplemented checks record a
    /// skip reason. Missing or inconsistent images block the checks that
    /// require them. Legend overlap needs both roles on the same face.
    /// Edge clearance needs an outline when there is artwork to check.
    /// Paste overhang and solder mask expansion require an unambiguous
    /// surface image. They lend individual copper features in board
    /// order. HyperDRC joins them before inward offsets. A bare face
    /// supplies an empty cover. Failure to reserve the cover buffers
    /// yields a blocking geometry uncertainty.
    /// Findings on available faces survive an uncertain result elsewhere.
    /// This covers materialized features only. Review process omissions
    /// in the source report for intent that never reached materialization.
    ///
    /// Validate and encode the current profile before consuming the check
    /// iterator, including for an empty plan. A failure returns
    /// [`DrcReadinessError`] without executing any check. The profile digest
    /// covers the capability fields only. Separate adapter thresholds and
    /// selected layers are outside that digest.
    pub fn run_readiness_selected(
        &self,
        policy: &DrcReadinessPolicy,
        checks: impl IntoIterator<Item = Check>,
    ) -> Result<HyperDrcReadinessReport, DrcReadinessError> {
        let boards = std::slice::from_ref(&self.board);
        let profile = &policy.capability_profile;
        profile.validate().map_err(DrcReadinessError::Profile)?;
        let profile_digest = profile
            .digest()
            .map_err(|error| DrcReadinessError::Digest(error.into()))?;
        let mut stackup = self.stackup.clone();
        stackup.fabricator_profile = Some(profile.id.clone());
        stackup.fabrication_capability = profile.stackup.clone();
        let minimum_route_width = profile
            .drilling
            .minimum_routed_slot
            .as_ref()
            .unwrap_or(&policy.minimum_route_width);
        let minimum_mask_spacing = profile
            .imaging
            .minimum_mask_dam
            .as_ref()
            .unwrap_or(&policy.minimum_mask_spacing);
        let minimum_silkscreen_width = profile
            .imaging
            .minimum_legend_width
            .as_ref()
            .unwrap_or(&policy.minimum_silkscreen_width);
        let process_board_edge_clearance = profile
            .imaging
            .minimum_copper_to_edge
            .as_ref()
            .unwrap_or(&policy.process_board_edge_clearance);
        let mut violations = Vec::new();
        let mut test_coverage = NativeTestCoverageReport::default();
        let runner = ReadinessRunner::new(checks).with_context(ReadinessContext {
            policy_digest: Some(profile_digest.clone()),
            ..ReadinessContext::default()
        });
        let coverage = runner
            .run(&mut violations, |check, violations| {
                match check {
                    Check::StackupReadiness => {
                        violations.extend(stackup_readiness(Some(&stackup), boards));
                    }
                    Check::NetConstraintReadiness => {
                        violations.extend(net_constraint_readiness(
                            &self.net_classes,
                            Some(&stackup),
                            boards,
                            &policy.selected_layers,
                        ));
                    }
                    Check::AuthoredKeepoutReadiness => {
                        violations.extend(authored_keepout_readiness(
                            &self.board,
                            &self.authored_keepouts,
                            &policy.minimum_keepout_report_area,
                        ));
                    }
                    Check::AuthoredRoutedSlotReadiness => {
                        violations.extend(authored_routed_slot_readiness(
                            &self.authored_slots,
                            minimum_route_width,
                        ));
                    }
                    Check::AuthoredComponentReadiness => {
                        violations.extend(authored_component_readiness(
                            &self.expected_component_sources,
                            &self.authored_components,
                            &self.authored_keepouts,
                            &policy.minimum_component_report_area,
                        ));
                    }
                    Check::AuthoredFunctionalRoleReadiness => {
                        violations.extend(authored_functional_role_readiness(&self.authored_roles));
                    }
                    Check::TestpointCoverageReadiness => {
                        let evaluation =
                            native_testpoint_coverage(&self.test_requirements, &self.test_access);
                        test_coverage = evaluation.report;
                        violations.extend(evaluation.violations);
                    }
                    Check::MinimumMaskOpening => {
                        for process in self.mask_layers() {
                            violations.extend(minimum_mask_opening(
                                &process.name,
                                &process.region,
                                &policy.minimum_mask_opening,
                                &policy.minimum_process_report_area,
                            ));
                        }
                    }
                    Check::SolderMaskOpeningSpacing => {
                        for process in self.mask_layers() {
                            violations.extend(solder_mask_opening_spacing(
                                &process.name,
                                &process.region,
                                minimum_mask_spacing,
                                &policy.minimum_process_report_area,
                            ));
                        }
                    }
                    Check::SolderMaskBoardEdgeClearance => {
                        if let Some(board_outline) = &self.board.board_outline {
                            for process in self.mask_layers() {
                                violations.extend(solder_mask_board_edge_clearance(
                                    &process.name,
                                    &process.region,
                                    "board-outline",
                                    board_outline,
                                    process_board_edge_clearance,
                                    &policy.minimum_process_report_area,
                                ));
                            }
                        }
                    }
                    Check::SolderMaskExpansion => {
                        let mut unavailable = None;
                        for process in self.mask_layers() {
                            if let Some(copper) = self.surface_copper(process.role) {
                                violations.extend(solder_mask_expansion_from_features(
                                    &copper.name,
                                    self.copper_regions(&copper.name),
                                    &process.name,
                                    &process.region,
                                    &policy.maximum_mask_expansion,
                                    &policy.minimum_process_report_area,
                                ));
                            } else {
                                unavailable = Some(&process.name);
                            }
                        }
                        if let Some(name) = unavailable {
                            return Ok(CheckRunDisposition::Uncertain(format!(
                                "surface copper unavailable for {name}"
                            )));
                        }
                    }
                    Check::PasteOverhang => {
                        let mut unavailable = None;
                        for process in self.paste_layers() {
                            if let Some(copper) = self.surface_copper(process.role) {
                                violations.extend(paste_overhang_from_features(
                                    &process.name,
                                    &process.region,
                                    &copper.name,
                                    self.copper_regions(&copper.name),
                                    &policy.paste_overhang_tolerance,
                                    &policy.minimum_process_report_area,
                                ));
                            } else {
                                unavailable = Some(&process.name);
                            }
                        }
                        if let Some(name) = unavailable {
                            return Ok(CheckRunDisposition::Uncertain(format!(
                                "surface copper unavailable for {name}"
                            )));
                        }
                    }
                    Check::SilkscreenBoardEdgeClearance => {
                        if let Some(board_outline) = &self.board.board_outline {
                            for process in self.silkscreen_layers() {
                                violations.extend(silkscreen_board_edge_clearance(
                                    &process.name,
                                    &process.region,
                                    "board-outline",
                                    board_outline,
                                    process_board_edge_clearance,
                                    &policy.minimum_process_report_area,
                                ));
                            }
                        }
                    }
                    Check::SilkscreenMinWidth => {
                        for process in self.silkscreen_layers() {
                            violations.extend(silkscreen_min_width(
                                &process.name,
                                &process.region,
                                minimum_silkscreen_width,
                                &policy.minimum_process_report_area,
                            ));
                        }
                    }
                    Check::SilkscreenOverlap => {
                        for process in self.silkscreen_layers() {
                            if let Some(mask) = self.side_mask(process.role) {
                                violations.extend(silkscreen_overlap(
                                    &process.name,
                                    &process.region,
                                    &mask.name,
                                    &mask.region,
                                    &policy.minimum_process_report_area,
                                ));
                            }
                        }
                    }
                    _ => {
                        return Ok::<_, std::convert::Infallible>(CheckRunDisposition::Skipped(
                            "native handoff does not yet implement this registered check".into(),
                        ));
                    }
                }
                if let Some(reason) = self.process_coverage_gap(check) {
                    return Ok(CheckRunDisposition::Uncertain(reason));
                }
                Ok(CheckRunDisposition::Executed)
            })
            .expect("native readiness check adapter is infallible");
        let evidence_context = finding_context(&profile_digest);
        for violation in &mut violations {
            violation.bind_evidence_context(&evidence_context);
        }
        let mut promoted_impedance_findings = 0;
        if policy.impedance_target_policy == ImpedanceTargetPolicy::ReleaseBlocking {
            for violation in &mut violations {
                if violation.check() == NET_IMPEDANCE_TARGET_READINESS_CHECK
                    && violation.promote_to_error()
                {
                    promoted_impedance_findings += 1;
                }
            }
        }
        Ok(HyperDrcReadinessReport {
            predicate_policy: self.predicate_policy,
            predicate_certainty: self.predicate_certainty,
            violations,
            coverage,
            test_coverage,
            capability_profile_id: profile.id.clone(),
            capability_profile_revision: profile.revision.clone(),
            capability_profile_digest: profile_digest,
            impedance_target_policy: policy.impedance_target_policy,
            promoted_impedance_findings,
        })
    }

    /// Identify the first missing prerequisite in role order after evaluating
    /// the available images. An absent role with no materialized features is
    /// empty. A missing aggregate for a populated role is inconclusive.
    fn process_coverage_gap(&self, check: Check) -> Option<String> {
        use ProcessLayerRole::*;
        for &role in &self.required_process_layers {
            let required = match check {
                Check::MinimumMaskOpening
                | Check::SolderMaskOpeningSpacing
                | Check::SolderMaskBoardEdgeClearance
                | Check::SolderMaskExpansion => matches!(role, FrontSolderMask | BackSolderMask),
                Check::PasteOverhang => matches!(role, FrontPaste | BackPaste),
                Check::SilkscreenMinWidth | Check::SilkscreenBoardEdgeClearance => {
                    matches!(role, FrontSilkscreen | BackSilkscreen)
                }
                Check::SilkscreenOverlap => match role {
                    FrontSolderMask => self.required_process_layers.contains(&FrontSilkscreen),
                    BackSolderMask => self.required_process_layers.contains(&BackSilkscreen),
                    FrontSilkscreen => self.required_process_layers.contains(&FrontSolderMask),
                    BackSilkscreen => self.required_process_layers.contains(&BackSolderMask),
                    _ => false,
                },
                _ => return None,
            };
            if !required {
                continue;
            }
            let name = process_role_name(role);
            if let Some(reason) = self.omissions.iter().find_map(|issue| match issue {
                DrcHandoffOmission::BlockedProcessLayer {
                    role: blocked,
                    blocker,
                } if *blocked == role => Some(blocker),
                _ => None,
            }) {
                return Some(format!("{name} unavailable ({reason})"));
            }
            if self
                .process_layers
                .iter()
                .filter(|image| image.role == role)
                .count()
                != 1
            {
                return Some(format!("unique process image unavailable for {name}"));
            }
            if matches!(
                check,
                Check::SolderMaskBoardEdgeClearance | Check::SilkscreenBoardEdgeClearance
            ) && self.board.board_outline.is_none()
            {
                return Some(format!("board outline unavailable for {name}"));
            }
            if matches!(check, Check::PasteOverhang | Check::SolderMaskExpansion)
                && let Some(copper) = self.surface_copper(role)
                && self.omissions.iter().any(|issue| match issue {
                    DrcHandoffOmission::BlockedLayerUnion { layer, .. } => *layer == copper.layer.0,
                    _ => false,
                })
            {
                return Some(format!("surface copper lacks source evidence for {name}"));
            }
        }
        None
    }

    /// Lend every feature on this conductor in board order. The paste
    /// and mask checks own any buffering needed for inward offsets.
    fn copper_regions<'a>(&'a self, layer: &'a str) -> impl Iterator<Item = &'a PcbRegion> {
        self.board
            .copper
            .iter()
            .filter(move |feature| feature.layer == layer)
            .map(|feature| &feature.region)
    }

    /// Select available front and back solder-mask opening images in handoff order.
    fn mask_layers(&self) -> impl Iterator<Item = &DrcProcessLayer> {
        self.process_layers.iter().filter(|process| {
            matches!(
                process.role,
                ProcessLayerRole::FrontSolderMask | ProcessLayerRole::BackSolderMask
            )
        })
    }

    /// Visit both sides’ stencil apertures, preserving their source order.
    fn paste_layers(&self) -> impl Iterator<Item = &DrcProcessLayer> {
        self.process_layers.iter().filter(|process| {
            matches!(
                process.role,
                ProcessLayerRole::FrontPaste | ProcessLayerRole::BackPaste
            )
        })
    }

    /// Visit retained legend images on either side for edge, width and mask checks.
    fn silkscreen_layers(&self) -> impl Iterator<Item = &DrcProcessLayer> {
        self.process_layers.iter().filter(|process| {
            matches!(
                process.role,
                ProcessLayerRole::FrontSilkscreen | ProcessLayerRole::BackSilkscreen
            )
        })
    }

    /// Match the outer conductor in physical stackup order. An absent image
    /// or ambiguous conductor label cannot establish a surface comparison.
    fn surface_copper(&self, role: ProcessLayerRole) -> Option<&DrcCopperLayerImage> {
        let mut conductors = self
            .stackup
            .layers
            .iter()
            .filter(|layer| layer.kind == DrcStackupLayerKind::Copper);
        let side = match role {
            ProcessLayerRole::FrontSolderMask
            | ProcessLayerRole::FrontPaste
            | ProcessLayerRole::FrontSilkscreen => conductors.next(),
            ProcessLayerRole::BackSolderMask
            | ProcessLayerRole::BackPaste
            | ProcessLayerRole::BackSilkscreen => conductors.next_back(),
        }?;
        if conductors.any(|other| other.name == side.name) {
            return None;
        }
        let mut images = self
            .copper_layers
            .iter()
            .filter(|image| image.name == side.name);
        let image = images.next()?;
        images.next().is_none().then_some(image)
    }

    /// Find the first mask opening image on the same face as the supplied process.
    fn side_mask(&self, role: ProcessLayerRole) -> Option<&DrcProcessLayer> {
        let wanted = match role {
            ProcessLayerRole::FrontSolderMask
            | ProcessLayerRole::FrontPaste
            | ProcessLayerRole::FrontSilkscreen => ProcessLayerRole::FrontSolderMask,
            ProcessLayerRole::BackSolderMask
            | ProcessLayerRole::BackPaste
            | ProcessLayerRole::BackSilkscreen => ProcessLayerRole::BackSolderMask,
        };
        self.process_layers
            .iter()
            .find(|layer| layer.role == wanted)
    }
}

/// Preserve the authored electrical category, including all three extension identifiers.
fn authored_net_kind(kind: &NetKind) -> AuthoredNetKind {
    match kind {
        NetKind::Generic => AuthoredNetKind::Generic,
        NetKind::PowerSupply => AuthoredNetKind::PowerSupply,
        NetKind::Ground => AuthoredNetKind::Ground,
        NetKind::DigitalSignal => AuthoredNetKind::DigitalSignal,
        NetKind::AnalogSignal => AuthoredNetKind::AnalogSignal,
        NetKind::DifferentialPairMember => AuthoredNetKind::DifferentialPairMember,
        NetKind::Extension {
            namespace,
            name,
            version,
        } => AuthoredNetKind::Extension {
            namespace: namespace.clone(),
            name: name.clone(),
            version: version.clone(),
        },
    }
}

/// Carry the entire coverage method into exact matching, including procedure, chain or
/// justification text.
fn native_test_method(method: &TestCoverageMethod) -> NativeTestCoverageMethod {
    match method {
        TestCoverageMethod::PhysicalAccess => NativeTestCoverageMethod::PhysicalAccess,
        TestCoverageMethod::BoundaryScan { chain } => {
            NativeTestCoverageMethod::BoundaryScan(chain.clone())
        }
        TestCoverageMethod::Functional { procedure } => {
            NativeTestCoverageMethod::Functional(procedure.clone())
        }
        TestCoverageMethod::Waived { reason } => NativeTestCoverageMethod::Waived(reason.clone()),
        TestCoverageMethod::Untestable { reason } => {
            NativeTestCoverageMethod::Untestable(reason.clone())
        }
    }
}

/// Project assignments owned by this circuit, preserving semantic origins and physical
/// anchors. Use the first recognized distance parameter with a length dimension. HyperDRC
/// checks only the roles for which it defines endpoint rules.
fn authored_functional_role(
    circuit: &Circuit,
    materialized: &PcbMaterializationReport,
    intent: &DesignIntent,
    assignment: &FunctionalRoleAssignment,
) -> Option<AuthoredFunctionalRole> {
    if assignment.target.circuit() != &circuit.id {
        return None;
    }
    let target = role_semantic_target(&assignment.target);
    let subject = finding_subject(
        "functional-role",
        &role_subject_id(&assignment.target),
        intent,
        &target,
    );
    let endpoints = assignment
        .bindings
        .iter()
        .map(|binding| {
            let semantic_target = binding_semantic_target(&binding.target);
            AuthoredRoleEndpoint {
                name: crate::intent::canonical_role_binding(&binding.name).into(),
                net: binding
                    .target
                    .net_in(circuit)
                    .map(|net| net.as_str().to_owned()),
                locations: role_binding_locations(
                    circuit,
                    materialized,
                    assignment,
                    &binding.target,
                ),
                subject: Some(finding_subject(
                    match &binding.target {
                        FunctionalBindingTarget::Net { .. } => "net",
                        FunctionalBindingTarget::Pin { .. } => "pin",
                    },
                    &binding_subject_id(&binding.target),
                    intent,
                    &semantic_target,
                )),
            }
        })
        .collect();
    let maximum_distance = assignment
        .parameters
        .iter()
        .find(|(name, value)| {
            matches!(
                name.as_str(),
                "maximum-distance" | "spacing" | "maximum_distance"
            ) && value.dimension == QuantityDimension::Length
        })
        .map(|(_, value)| value.value.clone());
    Some(AuthoredFunctionalRole {
        subject,
        role: match &assignment.role {
            FunctionalRole::LowpassFilter => AuthoredFunctionalRoleKind::LowpassFilter,
            FunctionalRole::HighpassFilter => AuthoredFunctionalRoleKind::HighpassFilter,
            FunctionalRole::BandpassFilter => AuthoredFunctionalRoleKind::BandpassFilter,
            FunctionalRole::EmiFilter => AuthoredFunctionalRoleKind::EmiFilter,
            FunctionalRole::BuckRegulator => AuthoredFunctionalRoleKind::BuckRegulator,
            FunctionalRole::LdoRegulator => AuthoredFunctionalRoleKind::LdoRegulator,
            FunctionalRole::VoltageDivider => AuthoredFunctionalRoleKind::VoltageDivider,
            FunctionalRole::CrystalOscillator => AuthoredFunctionalRoleKind::CrystalOscillator,
            FunctionalRole::OpAmpStage => AuthoredFunctionalRoleKind::OpAmpStage,
            FunctionalRole::DecouplingCapacitor => AuthoredFunctionalRoleKind::DecouplingCapacitor,
            FunctionalRole::BulkCapacitor => AuthoredFunctionalRoleKind::BulkCapacitor,
            FunctionalRole::CurrentSenseResistor => {
                AuthoredFunctionalRoleKind::CurrentSenseResistor
            }
            FunctionalRole::PullupResistor => AuthoredFunctionalRoleKind::PullupResistor,
            FunctionalRole::PulldownResistor => AuthoredFunctionalRoleKind::PulldownResistor,
            FunctionalRole::TerminationResistor => AuthoredFunctionalRoleKind::TerminationResistor,
            FunctionalRole::Extension {
                namespace,
                name,
                version,
            } => AuthoredFunctionalRoleKind::Extension {
                namespace: namespace.clone(),
                name: name.clone(),
                version: version.clone(),
            },
        },
        endpoints,
        maximum_distance,
    })
}

/// Collect local feature anchors for a bound net or pin. For a net on an instance role,
/// restrict the search to that instance’s pads. A pin binding requires both the named instance
/// and its retained pin identity.
fn role_binding_locations(
    circuit: &Circuit,
    materialized: &PcbMaterializationReport,
    assignment: &FunctionalRoleAssignment,
    target: &FunctionalBindingTarget,
) -> Vec<[Real; 2]> {
    let role_instance = match &assignment.target {
        FunctionalRoleTarget::Instance { instance, .. } => Some(instance),
        _ => None,
    };
    materialized
        .copper_features
        .iter()
        .filter(|feature| match target {
            FunctionalBindingTarget::Net {
                circuit: target_circuit,
                net,
            } => {
                target_circuit == &circuit.id
                    && feature.net.as_ref() == Some(net)
                    && role_instance.is_none_or(|role_instance| {
                        matches!(
                            &feature.identity,
                            MaterializedCopperIdentity::Pad { instance, .. }
                                if instance == role_instance
                        )
                    })
            }
            FunctionalBindingTarget::Pin {
                circuit: target_circuit,
                instance: target_instance,
                pin,
            } => {
                target_circuit == &circuit.id
                    && matches!(
                        &feature.identity,
                        MaterializedCopperIdentity::Pad {
                            instance,
                            pin: Some(feature_pin),
                            ..
                        } if instance == target_instance && feature_pin == pin
                    )
            }
        })
        .map(|feature| [feature.anchor.x.clone(), feature.anchor.y.clone()])
        .collect()
}

/// Return the local display label for a role finding, with scope kept separately by the
/// semantic target.
fn role_subject_id(target: &FunctionalRoleTarget) -> String {
    match target {
        FunctionalRoleTarget::Circuit(circuit) => circuit.as_str().to_owned(),
        FunctionalRoleTarget::Instance { instance, .. } => instance.as_str().to_owned(),
        FunctionalRoleTarget::Subcircuit { instance, .. } => instance.as_str().to_owned(),
    }
}

/// Reconstruct the full owner key used to look up authored role provenance.
fn role_semantic_target(target: &FunctionalRoleTarget) -> SemanticTarget {
    match target {
        FunctionalRoleTarget::Circuit(circuit) => SemanticTarget::Circuit(circuit.clone()),
        FunctionalRoleTarget::Instance { circuit, instance } => SemanticTarget::Instance {
            circuit: circuit.clone(),
            instance: instance.clone(),
        },
        FunctionalRoleTarget::Subcircuit { circuit, instance } => SemanticTarget::Subcircuit {
            circuit: circuit.clone(),
            instance: instance.clone(),
        },
    }
}

/// Render a local endpoint label for findings. The colon-separated pin spelling alone cannot
/// recover arbitrary instance and pin names.
fn binding_subject_id(target: &FunctionalBindingTarget) -> String {
    match target {
        FunctionalBindingTarget::Net { net, .. } => net.as_str().to_owned(),
        FunctionalBindingTarget::Pin { instance, pin, .. } => {
            format!("{}:{}", instance.as_str(), pin.as_str())
        }
    }
}

/// Preserve circuit scope and both parts of a pin reference in the origin lookup.
fn binding_semantic_target(target: &FunctionalBindingTarget) -> SemanticTarget {
    match target {
        FunctionalBindingTarget::Net { circuit, net } => SemanticTarget::Net {
            circuit: circuit.clone(),
            net: net.clone(),
        },
        FunctionalBindingTarget::Pin {
            circuit,
            instance,
            pin,
        } => SemanticTarget::Pin {
            circuit: circuit.clone(),
            instance: instance.clone(),
            pin: pin.clone(),
        },
    }
}

/// Attach the first matching semantic origin, leaving the source absent when no origin was
/// authored.
fn finding_subject(
    kind: &str,
    id: &str,
    intent: &DesignIntent,
    target: &SemanticTarget,
) -> FindingSubject {
    FindingSubject {
        kind: kind.into(),
        id: id.into(),
        source: intent
            .origins
            .iter()
            .find(|origin| &origin.target == target)
            .map(|origin| finding_source_span(&origin.span)),
    }
}

/// Copy both byte offsets and line and column coordinates without rebasing the source range.
fn finding_source_span(span: &SourceSpan) -> FindingSourceSpan {
    FindingSourceSpan {
        uri: span.uri.clone(),
        start: FindingSourcePosition {
            byte: span.start.byte,
            line: span.start.line,
            column: span.start.column,
        },
        end: FindingSourcePosition {
            byte: span.end.byte,
            line: span.end.line,
            column: span.end.column,
        },
    }
}

/// Prefer a complete polygonal courtyard union. Retain any courtyard omissions while trying
/// the package body, then record missing coverage if both sources fail.
fn component_envelope(
    layout: &PcbLayout,
    placement: &crate::PcbPlacement,
    omissions: &mut Vec<DrcHandoffOmission>,
) -> Option<AuthoredComponentEnvelope> {
    let Some(pattern) = layout
        .land_patterns
        .iter()
        .find(|pattern| pattern.id == placement.land_pattern)
    else {
        omissions.push(DrcHandoffOmission::MissingComponentEnvelope(
            placement.instance.as_str().to_owned(),
        ));
        return None;
    };
    match courtyard_profile(pattern, placement, omissions) {
        Ok(Some(profile)) => {
            return Some(authored_component(
                placement,
                profile,
                AuthoredComponentEnvelopeKind::Courtyard,
            ));
        }
        Ok(None) => {}
        Err(error) => omissions.push(DrcHandoffOmission::ProfileConstruction {
            source: format!("courtyard:{}", placement.instance.as_str()),
            error,
        }),
    }
    if let Some(body) = &pattern.body {
        match placed_polygon(&body.outline, placement) {
            Ok(profile) if !profile.is_empty() => {
                return Some(authored_component(
                    placement,
                    profile,
                    AuthoredComponentEnvelopeKind::Body,
                ));
            }
            Err(error) => omissions.push(DrcHandoffOmission::ProfileConstruction {
                source: format!("body:{}", placement.instance.as_str()),
                error,
            }),
            Ok(_) => omissions.push(DrcHandoffOmission::InvalidComponentEnvelope(format!(
                "body:{}",
                placement.instance.as_str()
            ))),
        }
    }
    omissions.push(DrcHandoffOmission::MissingComponentEnvelope(
        placement.instance.as_str().to_owned(),
    ));
    None
}

/// Check each authored courtyard graphic before combining the profiles.
/// Keep individual omissions, but never use a subset as the envelope.
/// A table or union error belongs to the courtyard as a whole.
fn courtyard_profile(
    pattern: &crate::LandPattern,
    placement: &crate::PcbPlacement,
    omissions: &mut Vec<DrcHandoffOmission>,
) -> Result<Option<CurveRegion2>, csgrs::errors::ValidationError> {
    let graphics = pattern
        .graphics
        .iter()
        .filter(|graphic| graphic.layer == LayerRole::Courtyard);
    let count = graphics.clone().count();
    let mut profiles = crate::materialize::profile_table(count)?;
    for graphic in graphics {
        let LandPatternGraphicPrimitive::Polygon { vertices, .. } = &graphic.primitive else {
            omissions.push(DrcHandoffOmission::UnsupportedCourtyardGraphic {
                instance: placement.instance.as_str().to_owned(),
                graphic: graphic.id.as_str().to_owned(),
            });
            continue;
        };
        let profile = match placed_polygon(vertices, placement) {
            Ok(profile) => profile,
            Err(error) => {
                omissions.push(DrcHandoffOmission::ProfileConstruction {
                    source: format!(
                        "courtyard:{}:{}",
                        placement.instance.as_str(),
                        graphic.id.as_str()
                    ),
                    error,
                });
                continue;
            }
        };
        if profile.is_empty() {
            omissions.push(DrcHandoffOmission::InvalidComponentEnvelope(format!(
                "courtyard:{}:{}",
                placement.instance.as_str(),
                graphic.id.as_str()
            )));
        } else {
            profiles.push(profile);
        }
    }
    if profiles.len() != count {
        return Ok(None);
    }
    union_component_profiles(profiles)
}

/// Reserve the ordered coordinate pairs before cloning or placing any
/// vertex. Admission uses strict nonzero fill and can reject an invalid
/// ring or withhold a result when a predicate cannot be certified.
fn strict_polygon(
    vertices: &[hyperlattice::Point2],
    coordinates: impl Fn(&hyperlattice::Point2) -> [Real; 2],
) -> Result<CurveRegion2, csgrs::errors::ValidationError> {
    let mut rows = crate::materialize::profile_table(vertices.len())?;
    rows.extend(vertices.iter().map(coordinates));
    curve::polygon(&rows, csgrs::GeometryContext::STRICT)?.require_certified()
}

/// Place each local vertex in board coordinates before polygon admission.
/// A rejected table or ring yields no partial component envelope.
fn placed_polygon(
    vertices: &[hyperlattice::Point2],
    placement: &crate::PcbPlacement,
) -> Result<CurveRegion2, csgrs::errors::ValidationError> {
    strict_polygon(vertices, |point| {
        let point = placement.transform_point(point);
        [point.x, point.y]
    })
}

/// Combine courtyard pieces in order under strict decisions. No pieces
/// give no envelope. Preserve the first Boolean failure and discard the
/// incomplete union, even in an enclosing provisional evaluation.
fn union_component_profiles(
    profiles: Vec<CurveRegion2>,
) -> Result<Option<CurveRegion2>, csgrs::errors::ValidationError> {
    let mut profiles = profiles.into_iter();
    let Some(mut combined) = profiles.next() else {
        return Ok(None);
    };
    for profile in profiles {
        combined = curve::boolean(
            &combined,
            &profile,
            hypercurve::BooleanOp::Union,
            csgrs::GeometryContext::STRICT,
        )?
        .require_certified()?;
    }
    Ok(Some(combined))
}

/// Bind an already placed region to the instance, board face and selected source of its
/// envelope.
fn authored_component(
    placement: &crate::PcbPlacement,
    profile: CurveRegion2,
    kind: AuthoredComponentEnvelopeKind,
) -> AuthoredComponentEnvelope {
    AuthoredComponentEnvelope {
        source: placement.instance.as_str().to_owned(),
        side: match placement.side {
            BoardSide::Front => AuthoredComponentSide::Front,
            BoardSide::Back => AuthoredComponentSide::Back,
        },
        region: PcbRegion::new(
            profile,
            Some(LayerMetadata {
                name: format!("component:{}", placement.instance.as_str()),
            }),
        ),
        kind,
    }
}

/// Sum layer thicknesses and resolve dielectric evidence only for a stackup with an impedance target.
fn stackup_config(
    layout: &PcbLayout,
    materials: &PcbMaterialPropertyLibrary,
    omissions: &mut Vec<DrcHandoffOmission>,
    evidence: &mut Vec<DrcDielectricMaterialEvidence>,
) -> StackupConfig {
    let copper_layer_count = layout
        .stackup
        .layers
        .iter()
        .filter(|layer| matches!(layer.kind, StackupLayerKind::Conductor(_)))
        .count();
    let finished_thickness = layout
        .stackup
        .layers
        .iter()
        .fold(crate::Real::zero(), |sum, layer| {
            sum + layer.thickness.clone()
        });
    let impedance_controlled = layout
        .rules
        .net_classes
        .iter()
        .any(|class| class.target_impedance_ohms.is_some())
        || layout
            .rules
            .differential_pairs
            .iter()
            .any(|pair| pair.target_impedance_ohms.is_some());
    let properties = impedance_controlled
        .then(|| resolve_dielectric_properties(layout, materials, omissions, evidence))
        .flatten();
    StackupConfig {
        copper_layer_count: Some(copper_layer_count),
        finished_thickness: Some(finished_thickness),
        impedance_controlled: Some(impedance_controlled),
        material_family: properties
            .as_ref()
            .map(|properties| properties.materials.join(",")),
        material_dielectric_constant: properties
            .as_ref()
            .map(|properties| properties.relative_permittivity.clone()),
        material_loss_tangent: properties
            .as_ref()
            .map(|properties| properties.loss_tangent.clone()),
        layers: layout
            .stackup
            .layers
            .iter()
            .map(|layer| StackupLayerConfig {
                name: layer.name.clone(),
                kind: match layer.kind {
                    StackupLayerKind::Conductor(_) => DrcStackupLayerKind::Copper,
                    StackupLayerKind::Dielectric => DrcStackupLayerKind::Dielectric,
                    StackupLayerKind::SolderMask => DrcStackupLayerKind::SolderMask,
                    StackupLayerKind::Custom(_) => DrcStackupLayerKind::Other,
                },
                dielectric_thickness: matches!(layer.kind, StackupLayerKind::Dielectric)
                    .then(|| layer.thickness.clone()),
                ..StackupLayerConfig::default()
            })
            .collect(),
        ..StackupConfig::default()
    }
}

/// Board-wide scalars admitted for the impedance-controlled stackup.
#[derive(Debug)]
struct ResolvedDielectricProperties {
    /// Sorted distinct material handles represented by the dielectric layers.
    materials: Vec<String>,
    /// Exact positive value certified equal across the layers.
    relative_permittivity: Real,
    /// Exact nonnegative value certified equal across the layers.
    loss_tangent: Real,
}

/// One resolved scalar before pairing permittivity and loss tangent.
#[derive(Debug)]
struct ResolvedPcbMaterialProperty {
    /// Exact dimensionless scalar admitted by the sign guard for this property.
    value: Real,
    /// Published measurement labels for cross-property comparison.
    scope: MaterialPropertyScope,
    /// All rows considered by Hyperphysics for this kind, in insertion order.
    sources: Vec<SourceSpec>,
}

/// Collect per-layer evidence, requiring a common measurement scope within each pair.
/// Board-wide values require a complete set of layers at a common declared
/// test condition and certified scalar agreement. States belong to each material.
fn resolve_dielectric_properties(
    layout: &PcbLayout,
    materials: &PcbMaterialPropertyLibrary,
    omissions: &mut Vec<DrcHandoffOmission>,
    evidence: &mut Vec<DrcDielectricMaterialEvidence>,
) -> Option<ResolvedDielectricProperties> {
    if !layout
        .stackup
        .layers
        .iter()
        .any(|layer| layer.kind == StackupLayerKind::Dielectric)
    {
        omissions.push(DrcHandoffOmission::MissingDielectricLayer);
        return None;
    }
    let mut material_handles = BTreeSet::new();
    let mut relative_permittivities = Vec::new();
    let mut loss_tangents = Vec::new();
    let first_new_evidence = evidence.len();
    let mut complete = true;

    for layer in layout
        .stackup
        .layers
        .iter()
        .filter(|layer| layer.kind == StackupLayerKind::Dielectric)
    {
        let Some(material) = layer.material.as_deref() else {
            complete = false;
            omissions.push(DrcHandoffOmission::MissingDielectricMaterial {
                layer: layer.name.clone(),
            });
            continue;
        };
        material_handles.insert(material.to_owned());
        let Some(graph) = materials.get(material) else {
            complete = false;
            for property in [
                PcbDielectricProperty::RelativePermittivity,
                PcbDielectricProperty::LossTangent,
            ] {
                omissions.push(DrcHandoffOmission::UnresolvedDielectricProperty {
                    layer: layer.name.clone(),
                    material: material.to_owned(),
                    property,
                    issue: PcbMaterialPropertyIssue::Unknown,
                });
            }
            continue;
        };

        let mut resolve = |property| {
            resolve_dimensionless_property(graph, property).map_err(|issue| {
                omissions.push(DrcHandoffOmission::UnresolvedDielectricProperty {
                    layer: layer.name.clone(),
                    material: material.to_owned(),
                    property,
                    issue,
                });
            })
        };
        let relative_permittivity = resolve(PcbDielectricProperty::RelativePermittivity);
        let loss_tangent = resolve(PcbDielectricProperty::LossTangent);
        match (relative_permittivity, loss_tangent) {
            (Ok(relative_permittivity), Ok(loss_tangent)) => {
                if relative_permittivity.scope != loss_tangent.scope {
                    complete = false;
                    omissions.push(DrcHandoffOmission::IncompatibleDielectricMeasurements {
                        layer: layer.name.clone(),
                        material: material.to_owned(),
                        relative_permittivity: Box::new(relative_permittivity.scope),
                        loss_tangent: Box::new(loss_tangent.scope),
                    });
                    continue;
                }
                relative_permittivities
                    .push((material.to_owned(), relative_permittivity.value.clone()));
                loss_tangents.push((material.to_owned(), loss_tangent.value.clone()));
                evidence.push(DrcDielectricMaterialEvidence {
                    layer: layer.name.clone(),
                    material: material.to_owned(),
                    scope: relative_permittivity.scope,
                    relative_permittivity: relative_permittivity.value,
                    relative_permittivity_sources: relative_permittivity.sources,
                    loss_tangent: loss_tangent.value,
                    loss_tangent_sources: loss_tangent.sources,
                });
            }
            _ => complete = false,
        }
    }

    if let Some((first, rest)) = evidence[first_new_evidence..].split_first()
        && let Some(other) = rest
            .iter()
            .find(|other| first.scope.condition != other.scope.condition)
    {
        omissions.push(DrcHandoffOmission::IncompatibleDielectricLayerConditions {
            layers: [first.layer.clone(), other.layer.clone()],
        });
        return None;
    }
    let relative_permittivity = homogeneous_property(
        PcbDielectricProperty::RelativePermittivity,
        &relative_permittivities,
        omissions,
    );
    let loss_tangent = homogeneous_property(
        PcbDielectricProperty::LossTangent,
        &loss_tangents,
        omissions,
    );
    if !complete {
        return None;
    }
    Some(ResolvedDielectricProperties {
        materials: material_handles.into_iter().collect(),
        relative_permittivity: relative_permittivity?,
        loss_tangent: loss_tangent?,
    })
}

/// Select the numeric source's unit and strictly check the property's sign domain.
fn resolve_dimensionless_property(
    graph: &MaterialPropertyGraph,
    property: PcbDielectricProperty,
) -> Result<ResolvedPcbMaterialProperty, PcbMaterialPropertyIssue> {
    let resolution = graph.resolve(&MaterialPropertyKind::Custom(property.key().to_owned()));
    let issue = match resolution.status {
        PropertyResolutionStatus::ExactKnown => None,
        PropertyResolutionStatus::InvalidInterval => {
            Some(PcbMaterialPropertyIssue::InvalidInterval)
        }
        PropertyResolutionStatus::IncompatibleScope => {
            Some(PcbMaterialPropertyIssue::IncompatibleScope)
        }
        PropertyResolutionStatus::Undecided { needed, stage } => {
            Some(PcbMaterialPropertyIssue::Undecided { needed, stage })
        }
        PropertyResolutionStatus::Interval => Some(PcbMaterialPropertyIssue::Interval),
        PropertyResolutionStatus::Conflict => Some(PcbMaterialPropertyIssue::Conflict),
        PropertyResolutionStatus::ExternalProposal => {
            Some(PcbMaterialPropertyIssue::ExternalProposal)
        }
        PropertyResolutionStatus::Unknown => Some(PcbMaterialPropertyIssue::Unknown),
    };
    if let Some(issue) = issue {
        return Err(issue);
    }
    let (Some(PropertyValue::ExactScalar(value)), Some(scope)) =
        (resolution.value, resolution.scope)
    else {
        unreachable!("exact Hyperphysics resolution supplies a scalar and its measurement scope")
    };
    if scope.unit != "1" {
        return Err(PcbMaterialPropertyIssue::NonDimensionlessUnit);
    }
    match hyperlimit::classify_real_sign(&value, crate::PREDICATE_POLICY) {
        PredicateOutcome::Unknown { needed, stage } => {
            return Err(PcbMaterialPropertyIssue::Undecided { needed, stage });
        }
        PredicateOutcome::Decided { value: sign, .. } => match (property, sign) {
            (PcbDielectricProperty::RelativePermittivity, Sign::Negative | Sign::Zero) => {
                return Err(PcbMaterialPropertyIssue::NonPositive);
            }
            (PcbDielectricProperty::LossTangent, Sign::Negative) => {
                return Err(PcbMaterialPropertyIssue::Negative);
            }
            _ => {}
        },
    }
    Ok(ResolvedPcbMaterialProperty {
        value: *value,
        scope,
        sources: resolution.sources,
    })
}

/// Find a shared board value. A proved inequality with the first layer takes
/// precedence over an earlier unresolved comparison. Refusals carry both handles.
fn homogeneous_property(
    property: PcbDielectricProperty,
    values: &[(String, Real)],
    omissions: &mut Vec<DrcHandoffOmission>,
) -> Option<Real> {
    let ((first_material, first), rest) = values.split_first()?;
    let mut undecided = None;
    for (material, value) in rest {
        match hyperlimit::compare_reals(value, first, crate::PREDICATE_POLICY) {
            PredicateOutcome::Decided {
                value: Ordering::Equal,
                ..
            } => {}
            PredicateOutcome::Decided { .. } => {
                omissions.push(DrcHandoffOmission::HeterogeneousDielectricProperty {
                    property,
                    materials: values
                        .iter()
                        .map(|(material, _)| material.clone())
                        .collect::<BTreeSet<_>>()
                        .into_iter()
                        .collect(),
                });
                return None;
            }
            PredicateOutcome::Unknown { needed, stage } => {
                undecided.get_or_insert((material, needed, stage));
            }
        }
    }
    if let Some((material, needed, stage)) = undecided {
        omissions.push(DrcHandoffOmission::UndecidedDielectricHomogeneity {
            property,
            materials: [first_material.clone(), material.clone()],
            needed,
            stage,
        });
        return None;
    }
    Some(first.clone())
}

/// Use the first matching stackup conductor name, falling back to a numbered copper label for
/// an unregistered layer.
fn routing_layer_name(layout: &PcbLayout, index: u16) -> String {
    layout
        .stackup
        .layers
        .iter()
        .find_map(|layer| match layer.kind {
            StackupLayerKind::Conductor(candidate) if candidate.0 == index => {
                Some(layer.name.clone())
            }
            _ => None,
        })
        .unwrap_or_else(|| format!("copper-{index}"))
}

/// Assign stable side-specific manufacturing labels to mask, paste and legend findings.
fn process_role_name(role: ProcessLayerRole) -> &'static str {
    match role {
        ProcessLayerRole::FrontSolderMask => "F.Mask",
        ProcessLayerRole::BackSolderMask => "B.Mask",
        ProcessLayerRole::FrontPaste => "F.Paste",
        ProcessLayerRole::BackPaste => "B.Paste",
        ProcessLayerRole::FrontSilkscreen => "F.Silkscreen",
        ProcessLayerRole::BackSilkscreen => "B.Silkscreen",
    }
}

/// Exercise profile failures, dielectric evidence and impedance policy across the PCB
/// handoff.
#[cfg(test)]
mod tests {
    use hyperlattice::Point2;
    use hyperpath::TraceLayer;
    use hyperphysics::{MaterialAssertion, MaterialState, PropertyValue, SourceSpec};

    use super::*;
    use crate::{
        BoardId, BoardOutline, CircuitId, NetClass, NetClassId, NetId, PcbStackup, StackupLayer,
    };

    /// Construct exact fixture dimensions and material constants from an integer ratio with a
    /// nonzero denominator.
    fn exact_ratio(numerator: i64, denominator: i64) -> Real {
        (Real::from(numerator) / Real::from(denominator)).expect("nonzero denominator")
    }

    /// Place the test footprint on the front face without translation or rotation.
    fn test_placement() -> crate::PcbPlacement {
        crate::PcbPlacement {
            instance: crate::CircuitInstanceId::new("U1").unwrap(),
            land_pattern: crate::LandPatternId::new("test").unwrap(),
            position: Point2::origin(),
            rotation_degrees: Real::zero(),
            side: crate::BoardSide::Front,
        }
    }

    /// The former per-vertex handle table could abort before polygon admission.
    /// Refuse the replacement coordinate table and require a feature-qualified
    /// omission, then retry the same layout without losing the polygon.
    #[test]
    fn keepout_storage_failure_preserves_identity_and_retry() {
        let (_, mut layout, report) = handoff_fixture();
        let boundary = (0..31)
            .map(|x| Point2::new(x.into(), (x * x).into()))
            .collect();
        layout.keepouts.push(crate::PcbKeepout {
            id: crate::KeepoutId::new("curved-edge").unwrap(),
            boundary,
            scope: crate::KeepoutScope::All,
        });
        let run = || HyperDrcHandoff::from_materialization(&layout, &report);
        let rows = std::alloc::Layout::array::<[Real; 2]>(31).unwrap();
        let failed = crate::test_allocation::refuse(Some(rows), 0, run);
        assert!(failed.authored_keepouts.is_empty());
        assert!(failed.omissions.iter().any(|omission| matches!(omission,
            DrcHandoffOmission::ProfileConstruction {
                source, error: csgrs::errors::ValidationError::AllocationFailed { elements: 31 },
            } if source == "keepout:curved-edge"
        )));
        assert!(
            !failed
                .omissions
                .iter()
                .any(|o| matches!(o, DrcHandoffOmission::InvalidKeepoutGeometry(_)))
        );
        let recovered = run();
        assert_eq!(recovered.authored_keepouts.len(), 1);
        assert!(
            !recovered
                .omissions
                .iter()
                .any(|o| matches!(o, DrcHandoffOmission::ProfileConstruction { .. }))
        );
    }

    /// A refused placed polygon is missing coverage, not evidence that
    /// the package is malformed. A courtyard table failure must remain
    /// visible when the body can independently supply the envelope.
    #[test]
    fn component_storage_preserves_blockers_across_body_fallback() {
        let mut layout = controlled_layout(None);
        let placement = test_placement();
        let outline: Vec<_> = (0..31)
            .map(|x| Point2::new(x.into(), (x * x).into()))
            .collect();
        let mut pattern = crate::LandPattern {
            id: placement.land_pattern.clone(),
            pads: vec![],
            pin_map: vec![],
            models: vec![],
            graphics: vec![],
            body: Some(crate::LandPatternBody {
                outline: outline.clone(),
                height: Real::one(),
                standoff: Real::zero(),
            }),
        };
        layout.land_patterns.push(pattern.clone());
        let mut omissions = Vec::new();
        let rows = std::alloc::Layout::array::<[Real; 2]>(31).unwrap();
        let failed = crate::test_allocation::refuse(Some(rows), 0, || {
            component_envelope(&layout, &placement, &mut omissions)
        });
        assert!(failed.is_none());
        assert!(matches!(&omissions[..],[
            DrcHandoffOmission::ProfileConstruction {source, error: csgrs::errors::ValidationError::AllocationFailed{elements:31}},
            DrcHandoffOmission::MissingComponentEnvelope(instance),
        ] if source=="body:U1" && instance=="U1"));
        pattern.graphics.push(crate::LandPatternGraphic {
            id: crate::LandPatternGraphicId::new("court").unwrap(),
            layer: LayerRole::Courtyard,
            stroke_width: None,
            primitive: LandPatternGraphicPrimitive::Polygon {
                vertices: outline,
                filled: true,
            },
        });
        *layout.land_patterns.last_mut().unwrap() = pattern;
        omissions.clear();
        let profiles = std::alloc::Layout::array::<CurveRegion2>(1).unwrap();
        let fallback = crate::test_allocation::refuse(Some(profiles), 0, || {
            component_envelope(&layout, &placement, &mut omissions)
        })
        .unwrap();
        assert_eq!(fallback.kind, AuthoredComponentEnvelopeKind::Body);
        assert!(
            matches!(&omissions[..],[DrcHandoffOmission::ProfileConstruction {source, error: csgrs::errors::ValidationError::AllocationFailed{elements:1}}] if source=="courtyard:U1")
        );
        omissions.clear();
        let retry = component_envelope(&layout, &placement, &mut omissions).unwrap();
        assert_eq!(retry.kind, AuthoredComponentEnvelopeKind::Courtyard);
        assert!(omissions.is_empty());
    }

    /// A cancelled two-piece courtyard union must retain its Boolean
    /// blocker. A fresh call on the same pieces fills the overlap once.
    #[test]
    fn courtyard_union_cancellation_and_retry() {
        use hypercurve::{
            CancellationToken, ExactCurveError, UncertaintyReason, WorkBudget, WorkKind,
        };
        let square = |x: i32| {
            strict_polygon(
                &[(x, 0), (x + 2, 0), (x + 2, 2), (x, 2)]
                    .map(|(x, y)| Point2::new(x.into(), y.into())),
                |p| [p.x.clone(), p.y.clone()],
            )
            .unwrap()
        };
        let profiles = vec![square(0), square(1)];
        let token = CancellationToken::new();
        token.cancel();
        let mut failure = None;
        let result = hypercurve::evaluate_with_cancellable_budget(
            hyperlimit::PredicatePolicy::STRICT,
            WorkBudget::UNLIMITED,
            &token,
            || {
                failure = Some(union_component_profiles(profiles.clone()).unwrap_err());
            },
        );
        assert_eq!(result.result.unwrap_err().kind(), WorkKind::Cancellation);
        let Some(csgrs::errors::ValidationError::ExactCurve(ExactCurveError::Blocked(blocker))) =
            failure
        else {
            panic!("missing union blocker")
        };
        assert_eq!(blocker.reason(), UncertaintyReason::BudgetExhausted);
        let union = union_component_profiles(profiles).unwrap().unwrap();
        assert_eq!(union.filled_area().unwrap(), Some(Real::from(6)));
        assert_eq!(union.boundary_paths().unwrap().len(), 1);
    }

    /// An empty polygon must retain its insufficient-vertices error and invalid-input
    /// classification. Check that a subsequent unit polygon still has unit area.
    #[test]
    fn placed_polygon_retains_constructor_failure_instead_of_an_empty_envelope() {
        let placement = test_placement();
        let error = placed_polygon(&[], &placement).unwrap_err();
        assert!(matches!(
            error,
            csgrs::errors::ValidationError::Curve(hypercurve::CurveError::InsufficientVertices)
        ));
        assert_eq!(
            error.kind(),
            csgrs::errors::ValidationErrorKind::InvalidInput
        );
        let unit = [
            Point2::origin(),
            Point2::new(Real::one(), Real::zero()),
            Point2::new(Real::one(), Real::one()),
            Point2::new(Real::zero(), Real::one()),
        ];
        assert_eq!(
            placed_polygon(&unit, &placement)
                .unwrap()
                .filled_area()
                .unwrap(),
            Some(Real::one())
        );
    }

    /// Give both dimensionless cured laminate properties the same nominal measurement
    /// condition and revision of the fixture datasheet.
    fn material_graph(relative_permittivity: Real, loss_tangent: Real) -> MaterialPropertyGraph {
        let mut graph = MaterialPropertyGraph::default();
        for (property, value) in [
            (PCB_RELATIVE_PERMITTIVITY_PROPERTY, relative_permittivity),
            (PCB_LOSS_TANGENT_PROPERTY, loss_tangent),
        ] {
            graph.push(MaterialAssertion {
                kind: MaterialPropertyKind::Custom(property.to_owned()),
                value: PropertyValue::exact_scalar(value),
                unit: "1".into(),
                state: MaterialState::Cured,
                condition: Some("datasheet nominal test condition".into()),
                source: SourceSpec::new("laminate-datasheet", "revision-a"),
            });
        }
        graph
    }

    /// Place a core of thickness 0.18 with an optional material reference between two 0.035
    /// conductors. The RF class requests 50 ± 5 ohms and a reference plane.
    fn controlled_layout(material: Option<&str>) -> PcbLayout {
        let mut layout = PcbLayout::new(
            BoardId::new("impedance-board").unwrap(),
            BoardOutline::rectangle(Real::from(10), Real::from(10))
                .expect("integer rectangle coordinates are strictly orderable"),
            PcbStackup {
                layers: vec![
                    StackupLayer {
                        name: "F.Cu".into(),
                        kind: StackupLayerKind::Conductor(TraceLayer(0)),
                        thickness: exact_ratio(35, 1_000),
                        material: Some("hyperphysics:material/copper".into()),
                    },
                    StackupLayer {
                        name: "Core".into(),
                        kind: StackupLayerKind::Dielectric,
                        thickness: exact_ratio(18, 100),
                        material: material.map(str::to_owned),
                    },
                    StackupLayer {
                        name: "B.Cu".into(),
                        kind: StackupLayerKind::Conductor(TraceLayer(1)),
                        thickness: exact_ratio(35, 1_000),
                        material: Some("hyperphysics:material/copper".into()),
                    },
                ],
            },
        );
        layout.rules.net_classes.push(NetClass {
            id: NetClassId::new("rf").unwrap(),
            parent: None,
            nets: vec![NetId::new("RF").unwrap()],
            min_trace_width: None,
            preferred_trace_width: None,
            min_clearance: None,
            preferred_via_land_diameter: None,
            preferred_via_drill_diameter: None,
            preferred_via_style: None,
            max_length: None,
            max_via_count: None,
            target_impedance_ohms: Some(Real::from(50)),
            impedance_tolerance_ohms: Some(Real::from(5)),
            requires_reference_plane: true,
        });
        layout
    }

    /// Retain the keepout ID and vertex error in the public omission. Reuse the materialized
    /// board with a repaired boundary and require a profile with no construction omission.
    #[test]
    fn keepout_constructor_failure_survives_the_public_handoff_and_recovers() {
        let mut layout = controlled_layout(None);
        layout.rules.net_classes.clear();
        let circuit = crate::Circuit::new(
            crate::CircuitId::new("constructor-regression").unwrap(),
            crate::TransientPolicy::Static,
            crate::AdapterKind::Dc,
        );
        let materialized = layout
            .materialize(
                &circuit,
                &crate::MaterializationContext::STRICT,
                crate::MaterializationOptions::default(),
            )
            .unwrap();
        layout.keepouts.push(crate::PcbKeepout {
            id: crate::KeepoutId::new("bad-ring").unwrap(),
            boundary: Vec::new(),
            scope: crate::KeepoutScope::All,
        });
        let failed = HyperDrcHandoff::from_materialization(&layout, &materialized);
        assert!(failed.authored_keepouts.is_empty());
        assert!(failed.omissions.iter().any(|omission| matches!(omission,
            DrcHandoffOmission::ProfileConstruction {
                source, error: csgrs::errors::ValidationError::Curve(hypercurve::CurveError::InsufficientVertices),
            } if source == "keepout:bad-ring"
        )));
        layout.keepouts[0].boundary = vec![
            Point2::origin(),
            Point2::new(Real::one(), Real::zero()),
            Point2::new(Real::one(), Real::one()),
            Point2::new(Real::zero(), Real::one()),
        ];
        let recovered = HyperDrcHandoff::from_materialization(&layout, &materialized);
        assert_eq!(recovered.authored_keepouts.len(), 1);
        assert!(
            !recovered
                .omissions
                .iter()
                .any(|omission| matches!(omission, DrcHandoffOmission::ProfileConstruction { .. }))
        );
    }

    /// Carry the nominal laminate values and their authority into an outer microstrip
    /// estimate. The narrow RF trace misses its target, blocking release by default and
    /// warning under advisory policy.
    #[test]
    fn hyperphysics_material_graph_enables_hyperdrc_impedance_estimate() {
        let layout = controlled_layout(Some("hyperphysics:material/fr4"));
        let materials = PcbMaterialPropertyLibrary::default().with_material(
            "hyperphysics:material/fr4",
            material_graph(exact_ratio(42, 10), exact_ratio(18, 1_000)),
        );
        let mut omissions = Vec::new();
        let mut evidence = Vec::new();
        let stackup = stackup_config(&layout, &materials, &mut omissions, &mut evidence);

        assert!(omissions.is_empty());
        assert_eq!(evidence.len(), 1);
        assert_eq!(evidence[0].layer, "Core");
        assert_eq!(
            evidence[0].relative_permittivity_sources[0].authority,
            "laminate-datasheet"
        );
        assert_eq!(
            stackup.material_dielectric_constant,
            Some(exact_ratio(42, 10))
        );
        assert_eq!(stackup.material_loss_tangent, Some(exact_ratio(18, 1_000)));

        let handoff = HyperDrcHandoff {
            predicate_policy: hyperlimit::PredicatePolicy::STRICT,
            predicate_certainty: csgrs::GeometryCertainty::Certified,
            required_process_layers: BTreeSet::new(),
            board: BoardModel {
                source: "impedance-board".into(),
                copper: vec![CopperFeature {
                    layer: "F.Cu".into(),
                    net: Some("RF".into()),
                    kind: CopperKind::Segment,
                    region: PcbRegion::new(
                        curve::rectangle(
                            exact_ratio(8, 100),
                            Real::one(),
                            csgrs::GeometryContext::STRICT,
                        )
                        .and_then(csgrs::GeometryOutcome::require_certified)
                        .expect("valid planar fixture"),
                        Some(LayerMetadata {
                            name: "route:rf".into(),
                        }),
                    ),
                    location: [Real::zero(), Real::zero()],
                }],
                drills: Vec::new(),
                board_outline: None,
                panel_features: None,
            },
            stackup,
            net_classes: vec![NetClassConfig {
                name: "rf".into(),
                nets: vec!["RF".into()],
                requires_impedance_control: Some(true),
                target_impedance_ohms: Some(Real::from(50)),
                impedance_tolerance_ohms: Some(Real::from(5)),
                ..NetClassConfig::default()
            }],
            dielectric_material_evidence: evidence,
            copper_layers: Vec::new(),
            process_layers: Vec::new(),
            authored_keepouts: Vec::new(),
            authored_slots: Vec::new(),
            expected_component_sources: Vec::new(),
            authored_components: Vec::new(),
            authored_nets: Vec::new(),
            authored_roles: Vec::new(),
            test_requirements: Vec::new(),
            test_access: Vec::new(),
            omissions,
        };
        let report = handoff
            .run_readiness(&DrcReadinessPolicy::default())
            .unwrap();
        assert!(report.violations.iter().any(|violation| {
            violation.check() == NET_IMPEDANCE_TARGET_READINESS_CHECK
                && violation.severity() == Severity::Error
                && violation.message().is_some_and(|message| {
                    message.contains("estimated outer microstrip impedance")
                        && message.contains("outside target")
                })
        }));
        assert!(!report.is_release_clean());
        assert_eq!(
            report.impedance_target_policy,
            ImpedanceTargetPolicy::ReleaseBlocking
        );
        assert_eq!(report.promoted_impedance_findings, 1);

        let advisory = handoff
            .run_readiness(&DrcReadinessPolicy {
                impedance_target_policy: ImpedanceTargetPolicy::Advisory,
                ..DrcReadinessPolicy::default()
            })
            .unwrap();
        assert!(advisory.is_release_clean());
        assert_eq!(advisory.promoted_impedance_findings, 0);
        assert!(advisory.violations.iter().any(|violation| {
            violation.check() == NET_IMPEDANCE_TARGET_READINESS_CHECK
                && violation.severity() == Severity::Warning
        }));
    }

    /// Conflicting measurement conditions for Dk and Df cannot describe a single layer.
    #[test]
    fn dielectric_pair_requires_matching_measurement_conditions() {
        let graph = material_graph(Real::from(4), Real::zero());
        let mut mixed = MaterialPropertyGraph::default();
        for mut row in graph.assertions().iter().cloned() {
            if row.kind == MaterialPropertyKind::Custom(PCB_LOSS_TANGENT_PROPERTY.into()) {
                row.condition = Some("different test frequency".into());
            }
            mixed.push(row);
        }
        let materials = PcbMaterialPropertyLibrary::default().with_material("core", mixed);
        let mut omissions = Vec::new();
        let mut evidence = Vec::new();
        let stackup = stackup_config(
            &controlled_layout(Some("core")),
            &materials,
            &mut omissions,
            &mut evidence,
        );
        assert!(stackup.material_dielectric_constant.is_none());
        assert!(stackup.material_loss_tangent.is_none());
        assert!(evidence.is_empty());
        let [
            DrcHandoffOmission::IncompatibleDielectricMeasurements {
                layer,
                material,
                relative_permittivity,
                loss_tangent,
            },
        ] = omissions.as_slice()
        else {
            panic!("expected one incompatible measurement pair, got {omissions:?}");
        };
        assert_eq!(layer, "Core");
        assert_eq!(material, "core");
        assert_eq!(
            relative_permittivity.condition.as_deref(),
            Some("datasheet nominal test condition")
        );
        assert_eq!(
            loss_tangent.condition.as_deref(),
            Some("different test frequency")
        );
    }

    /// An unused datasheet cell with a different unit cannot disqualify a resolved scalar.
    #[test]
    fn dielectric_units_come_from_the_resolved_measurement() {
        let mut graph = material_graph(Real::from(4), Real::zero());
        let mut missing = graph.assertions()[0].clone();
        missing.value = PropertyValue::Unknown;
        missing.unit = "unspecified".into();
        graph.push(missing);
        let materials = PcbMaterialPropertyLibrary::default().with_material("core", graph);
        let mut omissions = Vec::new();
        let mut evidence = Vec::new();
        let stackup = stackup_config(
            &controlled_layout(Some("core")),
            &materials,
            &mut omissions,
            &mut evidence,
        );
        assert_eq!(stackup.material_dielectric_constant, Some(Real::from(4)));
        assert!(omissions.is_empty());
    }

    /// A strict sign refusal for an exact loss tangent is a request for refinement.
    #[test]
    fn dielectric_sign_retains_the_native_refinement_receipt() {
        let loss = (Real::e() + Real::one()).sin()
            - Real::e().sin() * Real::one().cos()
            - Real::e().cos() * Real::one().sin()
            + Real::new("1e-700".parse().unwrap());
        let hyperlimit::PredicateOutcome::Unknown { needed, stage } =
            hyperlimit::classify_real_sign(&loss, hyperlimit::PredicatePolicy::STRICT)
        else {
            panic!("expected unresolved sign")
        };
        let materials = PcbMaterialPropertyLibrary::default()
            .with_material("core", material_graph(Real::from(4), loss));
        let mut omissions = Vec::new();
        let mut evidence = Vec::new();
        let stackup = stackup_config(
            &controlled_layout(Some("core")),
            &materials,
            &mut omissions,
            &mut evidence,
        );
        assert!(stackup.material_loss_tangent.is_none());
        assert_eq!(
            omissions,
            vec![DrcHandoffOmission::UnresolvedDielectricProperty {
                layer: "Core".into(),
                material: "core".into(),
                property: PcbDielectricProperty::LossTangent,
                issue: PcbMaterialPropertyIssue::Undecided { needed, stage }
            }]
        );
    }

    /// Different expression trees for one value are insufficient evidence of heterogeneity.
    #[test]
    fn dielectric_homogeneity_preserves_uncertainty() {
        let left = (Real::e() * Real::pi()).ln().unwrap();
        let right = Real::e().ln().unwrap() + Real::pi().ln().unwrap();
        let PredicateOutcome::Unknown { needed, stage } =
            hyperlimit::compare_reals(&right, &left, crate::PREDICATE_POLICY)
        else {
            panic!("expected unresolved logarithm identity");
        };
        let mut omissions = Vec::new();
        let values = vec![("A".into(), left), ("B".into(), right)];
        let property = PcbDielectricProperty::RelativePermittivity;
        assert_eq!(
            homogeneous_property(property, &values, &mut omissions),
            None
        );
        assert_eq!(
            omissions,
            vec![DrcHandoffOmission::UndecidedDielectricHomogeneity {
                property,
                materials: ["A".into(), "B".into()],
                needed,
                stage,
            }]
        );
        omissions.clear();
        let mut values = values;
        values.push(("C".into(), Real::from(4)));
        assert_eq!(
            homogeneous_property(property, &values, &mut omissions),
            None
        );
        assert_eq!(
            omissions,
            vec![DrcHandoffOmission::HeterogeneousDielectricProperty {
                property,
                materials: vec!["A".into(), "B".into(), "C".into()],
            }]
        );
    }

    /// Equal numbers at different test frequencies do not establish one board-wide measurement.
    #[test]
    fn dielectric_board_values_require_compatible_layer_conditions() {
        let mut layout = controlled_layout(Some("A"));
        let mut layer = layout.stackup.layers[1].clone();
        layer.name = "Core B".into();
        layer.material = Some("B".into());
        layout.stackup.layers.insert(2, layer);
        let first = material_graph(Real::from(4), Real::zero());
        let mut second = MaterialPropertyGraph::default();
        for mut row in first.assertions().iter().cloned() {
            row.condition = Some("different frequency".into());
            second.push(row);
        }
        let library = PcbMaterialPropertyLibrary::default()
            .with_material("A", first)
            .with_material("B", second);
        let mut omissions = Vec::new();
        let mut evidence = Vec::new();
        let stackup = stackup_config(&layout, &library, &mut omissions, &mut evidence);
        assert!(stackup.material_dielectric_constant.is_none());
        assert!(stackup.material_loss_tangent.is_none());
        assert_eq!(evidence.len(), 2);
        assert_eq!(
            evidence[0].scope.condition.as_deref(),
            Some("datasheet nominal test condition")
        );
        assert_eq!(
            evidence[1].scope.condition.as_deref(),
            Some("different frequency")
        );
        assert_eq!(
            omissions,
            vec![DrcHandoffOmission::IncompatibleDielectricLayerConditions {
                layers: ["Core".into(), "Core B".into()]
            }]
        );
    }

    /// A datasheet band excluding the nominal permittivity blocks the stackup handoff.
    #[test]
    fn disjoint_permittivity_assertions_withhold_stackup_evidence() {
        let material = "hyperphysics:material/fr4";
        let mut graph = material_graph(Real::from(4), exact_ratio(18, 1_000));
        let mut band = graph.assertions()[0].clone();
        band.value = PropertyValue::interval(Real::one(), Real::from(2)).unwrap();
        graph.push(band);
        let materials = PcbMaterialPropertyLibrary::default().with_material(material, graph);
        let mut omissions = Vec::new();
        let mut evidence = Vec::new();
        let stackup = stackup_config(
            &controlled_layout(Some(material)),
            &materials,
            &mut omissions,
            &mut evidence,
        );
        assert!(stackup.material_dielectric_constant.is_none());
        assert!(evidence.is_empty());
        assert_eq!(
            omissions,
            vec![DrcHandoffOmission::UnresolvedDielectricProperty {
                layer: "Core".into(),
                material: material.into(),
                property: PcbDielectricProperty::RelativePermittivity,
                issue: PcbMaterialPropertyIssue::Conflict,
            }]
        );
    }

    /// An unknown laminate withholds both board constants. Preserve independent omissions
    /// naming the core, material and each missing property.
    #[test]
    fn unresolved_material_properties_remain_release_auditable() {
        let layout = controlled_layout(Some("hyperphysics:material/fr4"));
        let mut omissions = Vec::new();
        let mut evidence = Vec::new();
        let stackup = stackup_config(
            &layout,
            &PcbMaterialPropertyLibrary::default(),
            &mut omissions,
            &mut evidence,
        );

        assert!(evidence.is_empty());
        assert!(stackup.material_dielectric_constant.is_none());
        assert!(stackup.material_loss_tangent.is_none());
        assert_eq!(
            omissions,
            vec![
                DrcHandoffOmission::UnresolvedDielectricProperty {
                    layer: "Core".into(),
                    material: "hyperphysics:material/fr4".into(),
                    property: PcbDielectricProperty::RelativePermittivity,
                    issue: PcbMaterialPropertyIssue::Unknown,
                },
                DrcHandoffOmission::UnresolvedDielectricProperty {
                    layer: "Core".into(),
                    material: "hyperphysics:material/fr4".into(),
                    property: PcbDielectricProperty::LossTangent,
                    issue: PcbMaterialPropertyIssue::Unknown,
                },
            ]
        );
    }

    /// Retain both layers’ evidence when their relative permittivities are 4.2 and 3.8.
    /// Report both materials and withhold a common value despite equal loss tangents.
    #[test]
    fn heterogeneous_dielectrics_are_not_collapsed_into_false_precision() {
        let mut layout = controlled_layout(Some("hyperphysics:material/fr4-a"));
        layout.stackup.layers.insert(
            2,
            StackupLayer {
                name: "In1.Cu".into(),
                kind: StackupLayerKind::Conductor(TraceLayer(2)),
                thickness: exact_ratio(35, 1_000),
                material: Some("hyperphysics:material/copper".into()),
            },
        );
        layout.stackup.layers.insert(
            3,
            StackupLayer {
                name: "Core B".into(),
                kind: StackupLayerKind::Dielectric,
                thickness: exact_ratio(18, 100),
                material: Some("hyperphysics:material/fr4-b".into()),
            },
        );
        let materials = PcbMaterialPropertyLibrary::default()
            .with_material(
                "hyperphysics:material/fr4-a",
                material_graph(exact_ratio(42, 10), exact_ratio(18, 1_000)),
            )
            .with_material(
                "hyperphysics:material/fr4-b",
                material_graph(exact_ratio(38, 10), exact_ratio(18, 1_000)),
            );
        let mut omissions = Vec::new();
        let mut evidence = Vec::new();
        let stackup = stackup_config(&layout, &materials, &mut omissions, &mut evidence);

        assert_eq!(evidence.len(), 2);
        assert!(stackup.material_dielectric_constant.is_none());
        assert!(omissions.iter().any(|omission| matches!(
            omission,
            DrcHandoffOmission::HeterogeneousDielectricProperty {
                property: PcbDielectricProperty::RelativePermittivity,
                materials,
            } if materials == &vec![
                "hyperphysics:material/fr4-a".to_owned(),
                "hyperphysics:material/fr4-b".to_owned(),
            ]
        )));
    }

    /// A delimiter inside a circuit name must not let a physical claim satisfy a
    /// requirement on a different circuit. Check the matched claim after repair.
    #[test]
    fn test_access_cannot_cover_a_different_qualified_net() {
        use crate::{TestAccess, TestRequirement, TestTarget};
        use hyperdrc::NativeTestCoverageStatus;
        let mut layout = controlled_layout(None);
        layout.rules.net_classes.clear();
        let circuit = Circuit::new(
            CircuitId::new("board").unwrap(),
            crate::TransientPolicy::Static,
            crate::AdapterKind::Dc,
        );
        let materialized = layout
            .materialize(
                &circuit,
                &crate::MaterializationContext::STRICT,
                crate::MaterializationOptions::default(),
            )
            .unwrap();
        let required = TestTarget::Net {
            circuit: circuit.id.clone(),
            net: NetId::new("A/net:B").unwrap(),
        };
        let mut intent = DesignForTestIntent {
            requirements: vec![TestRequirement {
                id: "probe".into(),
                target: required.clone(),
                accepted_methods: Vec::new(),
                source: None,
            }],
            access: vec![TestAccess {
                id: "TP1".into(),
                target: TestTarget::Net {
                    circuit: CircuitId::new("board/net:A").unwrap(),
                    net: NetId::new("B").unwrap(),
                },
                method: TestCoverageMethod::PhysicalAccess,
                position: Some(Point2::origin()),
                frame: crate::CoordinateFrame2::board_default(),
                side: crate::BoardSide::Front,
                reference: None,
                pad_or_pin: None,
                probe_diameter: Some(Real::one()),
            }],
            ..DesignForTestIntent::default()
        };
        let coverage = |intent: &DesignForTestIntent| {
            let handoff = HyperDrcHandoff::from_materialization_with_context(
                &layout,
                &materialized,
                &circuit,
                &PcbMaterialPropertyLibrary::default(),
                None,
                Some(intent),
            );
            native_testpoint_coverage(&handoff.test_requirements, &handoff.test_access)
        };
        let missing = coverage(&intent);
        assert_eq!(
            missing.report.records[0].status,
            NativeTestCoverageStatus::Missing
        );
        assert_eq!(missing.report.records[0].claim_id, None);
        assert_eq!(missing.violations.len(), 1);
        intent.access[0].target = required;
        let found = coverage(&intent);
        assert_eq!(
            found.report.records[0].status,
            NativeTestCoverageStatus::Accessible
        );
        assert_eq!(found.report.records[0].claim_id.as_deref(), Some("TP1"));
        assert!(found.violations.is_empty());
    }

    /// Materialize an empty double-sided board so each test can vary one handoff input.
    fn handoff_fixture() -> (Circuit, PcbLayout, PcbMaterializationReport) {
        let mut layout = controlled_layout(None);
        layout.rules.net_classes.clear();
        let circuit = Circuit::new(
            CircuitId::new("board").unwrap(),
            crate::TransientPolicy::Static,
            crate::AdapterKind::Dc,
        );
        let materialized = layout
            .materialize(
                &circuit,
                &crate::MaterializationContext::STRICT,
                crate::MaterializationOptions::default(),
            )
            .unwrap();
        (circuit, layout, materialized)
    }

    /// An exhausted solver scope must stop profile admission before the
    /// selected checks are pulled from the iterator. Fresh work can retry.
    #[test]
    fn readiness_retains_profile_work_denial() {
        use hypersolve::work_budget::{self, WorkBudget, WorkKind};
        use std::error::Error;
        let (_, layout, report) = handoff_fixture();
        let handoff = HyperDrcHandoff::from_materialization(&layout, &report);
        let policy = DrcReadinessPolicy::default();
        let outcome = work_budget::with_budget(WorkBudget::ZERO, || {
            let denied = work_budget::consume(WorkKind::RootRefinement, 1).unwrap_err();
            let plan = std::iter::from_fn(|| panic!("consumed an inadmissible plan"));
            let error = handoff.run_readiness_selected(&policy, plan).unwrap_err();
            assert_eq!(
                error,
                DrcReadinessError::Profile(hyperdrc::CapabilityProfileError::WorkDenied(denied))
            );
            assert_eq!(
                error.source().unwrap().source().unwrap().downcast_ref(),
                Some(&denied)
            );
        });
        assert!(outcome.result.is_err());
        assert!(
            handoff
                .run_readiness_selected(&policy, [])
                .unwrap()
                .is_release_clean()
        );
    }

    /// Exercise the codec error carrier with an injected serialization
    /// refusal. The built-in profiles themselves all encode successfully.
    #[test]
    fn profile_digest_error_keeps_the_codec_source() {
        use std::error::Error;
        let codec = serde_json::to_vec(&BTreeMap::from([(vec![1, 2], 0)])).unwrap_err();
        let error = DrcReadinessError::Digest(codec.into());
        assert_eq!(error.clone(), error);
        assert!(error.source().unwrap().is::<serde_json::Error>());
    }

    /// A slot has the same three plating states as a round drill. Preserve unknown
    /// intent as an omission alongside the slot geometry required by width checks.
    #[test]
    fn handoff_slot_retains_unspecified_plating() {
        let (_, layout, mut report) = handoff_fixture();
        report.drills.push(crate::DrillHit {
            source: "slot-1".into(),
            center: Point2::origin(),
            shape: DrillShape::Slot {
                start: Point2::origin(),
                end: Point2::new(Real::one(), Real::zero()),
                width: Real::one(),
            },
            plating: Plating::Unspecified,
        });
        let handoff = HyperDrcHandoff::from_materialization(&layout, &report);
        assert_eq!(
            handoff.omissions,
            [DrcHandoffOmission::UnspecifiedDrillPlating("slot-1".into())]
        );
        assert_eq!(handoff.authored_slots.len(), 1);
        assert!(handoff.board.drills.is_empty());
        for plating in [Plating::Plated, Plating::NonPlated] {
            report.drills[0].plating = plating;
            let handoff = HyperDrcHandoff::from_materialization(&layout, &report);
            assert!(handoff.omissions.is_empty());
            assert_eq!(handoff.authored_slots[0].plated, plating == Plating::Plated);
        }
    }

    /// A caller can change inheritance after materialization. The handoff must retain
    /// the failure and recover on the original report after repairing the class.
    #[test]
    fn handoff_preserves_net_class_failure() {
        let (_, mut layout, report) = handoff_fixture();
        layout.rules.net_classes = controlled_layout(None).rules.net_classes;
        let missing = NetClassId::new("missing").unwrap();
        layout.rules.net_classes[0].parent = Some(missing.clone());
        let handoff = HyperDrcHandoff::from_materialization(&layout, &report);
        assert!(handoff.net_classes.is_empty());
        assert!(
            handoff
                .omissions
                .contains(&DrcHandoffOmission::NetClassResolution(
                    crate::NetClassResolutionError::UnknownParent {
                        class: NetClassId::new("rf").unwrap(),
                        parent: missing
                    }
                ))
        );
        layout.rules.net_classes[0].parent = None;
        let repaired = HyperDrcHandoff::from_materialization(&layout, &report);
        assert_eq!(repaired.net_classes[0].name, "rf");
    }

    /// Selecting a permissive policy and consuming its terminal are distinct.
    /// Neither an empty check plan nor a local pass may change that receipt.
    #[test]
    fn handoff_retains_materialization_receipts() {
        let (_, layout, mut report) = handoff_fixture();
        for (policy, certainty) in [
            (
                hyperlimit::PredicatePolicy::STRICT,
                csgrs::GeometryCertainty::Certified,
            ),
            (
                hyperlimit::PredicatePolicy::APPROXIMATE_512,
                csgrs::GeometryCertainty::Certified,
            ),
            (
                hyperlimit::PredicatePolicy::APPROXIMATE_512,
                csgrs::GeometryCertainty::Approximate512Consumed,
            ),
        ] {
            report.predicate_policy = policy;
            report.predicate_certainty = certainty;
            let handoff = HyperDrcHandoff::from_materialization(&layout, &report);
            assert_eq!(
                (handoff.predicate_policy, handoff.predicate_certainty),
                (policy, certainty)
            );
            for checks in [vec![], vec![Check::MinimumMaskOpening]] {
                let result = handoff
                    .run_readiness_selected(&DrcReadinessPolicy::default(), checks)
                    .unwrap();
                assert!(result.is_release_clean());
                assert_eq!(
                    (result.predicate_policy, result.predicate_certainty),
                    (policy, certainty)
                );
            }
        }
    }

    /// Exercise missing images on both sides. A mask matters to legend overlap
    /// only on the same face. Empty roles do not require synthetic artwork.
    #[test]
    fn handoff_missing_process_coverage_follows_role_and_face() {
        use ProcessLayerRole::*;
        let (_, layout, empty) = handoff_fixture();
        let mask = [
            Check::MinimumMaskOpening,
            Check::SolderMaskOpeningSpacing,
            Check::SolderMaskBoardEdgeClearance,
            Check::SolderMaskExpansion,
        ];
        let legend = [
            Check::SilkscreenBoardEdgeClearance,
            Check::SilkscreenMinWidth,
        ];
        let both = [mask.as_slice(), &legend].concat();
        let same_face = [both.as_slice(), &[Check::SilkscreenOverlap]].concat();
        let checks = [
            same_face.as_slice(),
            &[Check::PasteOverhang, Check::AuthoredRoutedSlotReadiness],
        ]
        .concat();
        let policy = DrcReadinessPolicy::default();
        for (roles, blocked) in [
            (vec![], &[][..]),
            (vec![FrontSolderMask], mask.as_slice()),
            (vec![BackSolderMask], &mask),
            (vec![FrontPaste, BackPaste], &[Check::PasteOverhang]),
            (vec![FrontSilkscreen], &legend),
            (vec![BackSilkscreen, FrontSolderMask], both.as_slice()),
            (vec![BackSilkscreen, BackSolderMask], same_face.as_slice()),
            (vec![FrontSilkscreen, FrontSolderMask], &same_face),
        ] {
            let mut report = empty.clone();
            for &role in &roles {
                report
                    .process_features
                    .push(crate::MaterializedProcessFeature {
                        source: process_role_name(role).into(),
                        role,
                        kind: crate::ProcessFeatureKind::Artwork,
                        profile: curve::square(Real::one(), csgrs::GeometryContext::STRICT)
                            .and_then(csgrs::GeometryOutcome::require_certified)
                            .unwrap(),
                    });
            }
            let result = HyperDrcHandoff::from_materialization(&layout, &report)
                .run_readiness_selected(&policy, checks.iter().copied())
                .unwrap();
            assert_eq!(result.coverage.checks.len(), checks.len());
            for (check, record) in checks.iter().zip(&result.coverage.checks) {
                assert_eq!(
                    record.status,
                    if blocked.contains(check) {
                        hyperdrc::CheckExecutionStatus::Uncertain
                    } else {
                        hyperdrc::CheckExecutionStatus::Passed
                    },
                    "{roles:?} {record:?}"
                );
            }
        }
    }

    /// Neither a missing outline nor a removed aggregate can certify a board-edge check.
    #[test]
    fn handoff_edge_clearance_requires_both_inputs() {
        let (_, layout, mut report) = handoff_fixture();
        for role in [
            ProcessLayerRole::FrontSilkscreen,
            ProcessLayerRole::BackSolderMask,
        ] {
            let profile = curve::square(Real::one(), csgrs::GeometryContext::STRICT)
                .and_then(csgrs::GeometryOutcome::require_certified)
                .unwrap();
            report
                .process_features
                .push(crate::MaterializedProcessFeature {
                    source: process_role_name(role).into(),
                    role,
                    kind: crate::ProcessFeatureKind::Artwork,
                    profile: profile.clone(),
                });
            report.process_layers.push(crate::ProcessLayerImage {
                role,
                image: Some(profile),
                source_feature_count: 1,
                blocker: None,
            });
        }
        let original = HyperDrcHandoff::from_materialization(&layout, &report);
        for outline_missing in [false, true] {
            let mut handoff = original.clone();
            if outline_missing {
                handoff.board.board_outline = None;
            } else {
                handoff.process_layers.clear();
            }
            let result = handoff
                .run_readiness_selected(
                    &DrcReadinessPolicy::default(),
                    [
                        Check::SilkscreenBoardEdgeClearance,
                        Check::SolderMaskBoardEdgeClearance,
                    ],
                )
                .unwrap();
            assert_eq!(result.coverage.blocking_count(), 2);
            assert!(result.violations.is_empty());
        }
    }

    /// Front and back follow conductor order even when layer numbers run backwards.
    /// A failed front union must never borrow the successful back image.
    #[test]
    fn handoff_surface_checks_follow_stackup_order() {
        let (_, mut layout, mut report) = handoff_fixture();
        layout.stackup.layers[0].kind = StackupLayerKind::Conductor(TraceLayer(7));
        report.copper_layers = [1, 7]
            .map(|layer| crate::LayerImage {
                layer: TraceLayer(layer),
                copper: Some(
                    curve::square(Real::one(), csgrs::GeometryContext::STRICT)
                        .and_then(csgrs::GeometryOutcome::require_certified)
                        .unwrap(),
                ),
                source_feature_count: 1,
                blocker: None,
            })
            .into();
        let handoff = HyperDrcHandoff::from_materialization(&layout, &report);
        assert_eq!(
            handoff
                .surface_copper(ProcessLayerRole::FrontSolderMask)
                .unwrap()
                .name,
            "F.Cu"
        );
        assert_eq!(
            handoff
                .surface_copper(ProcessLayerRole::BackPaste)
                .unwrap()
                .name,
            "B.Cu"
        );
        report.copper_layers[1].copper = None;
        report.copper_layers[1].blocker = Some(crate::LayerImageError::Composition(Box::new(
            hypercurve::CurveError::StorageUnavailable.into(),
        )));
        report.process_layers.push(crate::ProcessLayerImage {
            role: ProcessLayerRole::FrontPaste,
            image: Some(
                curve::square(Real::one(), csgrs::GeometryContext::STRICT)
                    .and_then(csgrs::GeometryOutcome::require_certified)
                    .unwrap(),
            ),
            source_feature_count: 1,
            blocker: None,
        });
        let blocked = HyperDrcHandoff::from_materialization(&layout, &report);
        assert!(
            blocked
                .surface_copper(ProcessLayerRole::FrontPaste)
                .is_none()
        );
        assert!(blocked.omissions.iter().any(|issue| matches!(
            issue,
            DrcHandoffOmission::BlockedLayerUnion { layer: 7, .. }
        )));
        let readiness = blocked
            .run_readiness_selected(&DrcReadinessPolicy::default(), [Check::PasteOverhang])
            .unwrap();
        assert_eq!(readiness.coverage.blocking_count(), 1);
        assert!(!readiness.is_release_clean());
    }

    /// A populated opposite face cannot cover an aperture on a copper-free surface.
    #[test]
    fn handoff_empty_surface_has_no_paste_support() {
        let (_, layout, mut report) = handoff_fixture();
        report.copper_layers.push(crate::LayerImage {
            layer: TraceLayer(1),
            copper: Some(
                curve::square(Real::one(), csgrs::GeometryContext::STRICT)
                    .and_then(csgrs::GeometryOutcome::require_certified)
                    .unwrap(),
            ),
            source_feature_count: 1,
            blocker: None,
        });
        report.process_layers.push(crate::ProcessLayerImage {
            role: ProcessLayerRole::FrontPaste,
            image: Some(
                curve::square(Real::one(), csgrs::GeometryContext::STRICT)
                    .and_then(csgrs::GeometryOutcome::require_certified)
                    .unwrap(),
            ),
            source_feature_count: 1,
            blocker: None,
        });
        let handoff = HyperDrcHandoff::from_materialization(&layout, &report);
        let result = handoff
            .run_readiness_selected(&DrcReadinessPolicy::default(), [Check::PasteOverhang])
            .unwrap();
        // The synthetic paste has no source inventory. Keep the finding
        // while refusing to certify complete coverage.
        assert_eq!(result.coverage.blocking_count(), 1);
        assert!(!result.is_release_clean());
        assert!(
            result
                .violations
                .iter()
                .any(|finding| finding.check() == "paste-aperture-overhang"
                    && finding.layers().contains(&"F.Cu".to_owned()))
        );
    }

    /// A bare surface leaves a unit opening fully uncovered. Losing the
    /// layer image instead leaves both margin checks without a verdict.
    #[test]
    fn handoff_bare_and_missing_copper_have_distinct_margin_results() {
        use hyperdrc::CheckExecutionStatus::{Failed, Uncertain};

        let (_, layout, mut report) = handoff_fixture();
        for role in [
            ProcessLayerRole::FrontPaste,
            ProcessLayerRole::FrontSolderMask,
        ] {
            let profile = curve::square(Real::one(), csgrs::GeometryContext::STRICT)
                .and_then(csgrs::GeometryOutcome::require_certified)
                .unwrap();
            report
                .process_features
                .push(crate::MaterializedProcessFeature {
                    source: process_role_name(role).into(),
                    role,
                    kind: crate::ProcessFeatureKind::Artwork,
                    profile: profile.clone(),
                });
            report.process_layers.push(crate::ProcessLayerImage {
                role,
                image: Some(profile),
                source_feature_count: 1,
                blocker: None,
            });
        }
        let mut handoff = HyperDrcHandoff::from_materialization(&layout, &report);
        let review = |input: &HyperDrcHandoff| {
            input
                .run_readiness_selected(
                    &DrcReadinessPolicy::default(),
                    [Check::PasteOverhang, Check::SolderMaskExpansion],
                )
                .unwrap()
        };
        let bare = review(&handoff);
        assert_eq!(bare.coverage.checks.len(), 2);
        assert!(
            bare.coverage
                .checks
                .iter()
                .all(|record| record.status == Failed)
        );
        assert_eq!(bare.violations.len(), 2);
        for check in ["paste-aperture-overhang", "solder-mask-expansion"] {
            let finding = bare.violations.iter().find(|v| v.check() == check).unwrap();
            assert!(finding.layers().iter().any(|layer| layer == "F.Cu"));
            assert_eq!(finding.total_area(), 1.);
        }
        handoff.copper_layers.retain(|layer| layer.name != "F.Cu");
        let missing = review(&handoff);
        assert!(missing.violations.is_empty());
        assert_eq!(missing.coverage.blocking_count(), 2);
        assert!(
            missing
                .coverage
                .checks
                .iter()
                .all(|record| record.status == Uncertain)
        );
        assert!(!missing.is_release_clean());
    }

    /// Exercise a probe authored in inches with a reversed horizontal axis.
    fn framed_probe() -> DesignForTestIntent {
        let mut frame = crate::CoordinateFrame2::board_default();
        frame.unit = crate::LengthUnit::Inch;
        frame.x_direction = crate::AxisDirection::Negative;
        frame.handedness = crate::Handedness::LeftHanded;
        let target = crate::TestTarget::Net {
            circuit: CircuitId::new("board").unwrap(),
            net: NetId::new("BUS").unwrap(),
        };
        DesignForTestIntent {
            requirements: vec![crate::TestRequirement {
                id: "probe".into(),
                target: target.clone(),
                accepted_methods: vec![],
                source: None,
            }],
            access: vec![crate::TestAccess {
                id: "TP2".into(),
                target,
                method: TestCoverageMethod::PhysicalAccess,
                position: Some(Point2::new(exact_ratio(-1, 10), exact_ratio(1, 5))),
                frame,
                side: BoardSide::Front,
                reference: None,
                pad_or_pin: None,
                probe_diameter: Some(exact_ratio(1, 100)),
            }],
            ..Default::default()
        }
    }

    /// Use the direct public adapter, including its default millimetre coordinate convention.
    fn probe_handoff(intent: &DesignForTestIntent) -> HyperDrcHandoff {
        let (circuit, layout, report) = handoff_fixture();
        HyperDrcHandoff::from_materialization_with_context(
            &layout,
            &report,
            &circuit,
            &PcbMaterialPropertyLibrary::default(),
            None,
            Some(intent),
        )
    }

    /// Convert both coordinates exactly and refuse a contradictory axis declaration
    /// before a native coverage record can claim physical access.
    #[test]
    fn handoff_probe_uses_board_axes_and_units() {
        let mut intent = framed_probe();
        let handoff = probe_handoff(&intent);
        assert_eq!(
            handoff.test_access[0].locations,
            [[exact_ratio(127, 50), exact_ratio(127, 25)]]
        );
        let (circuit, layout, report) = handoff_fixture();
        let mils = HyperDrcHandoff::project_board(
            &layout,
            &report,
            &circuit,
            &PcbMaterialPropertyLibrary::default(),
            None,
            Some(&intent),
            crate::FabricationLengthUnit::Mil,
        );
        assert_eq!(
            mils.test_access[0].locations,
            [[Real::from(100), Real::from(200)]]
        );
        intent.access[0].frame.handedness = crate::Handedness::RightHanded;
        let invalid = probe_handoff(&intent);
        assert!(!invalid.omissions.is_empty());
        assert!(invalid.test_access[0].locations.is_empty());
        let readiness = invalid
            .run_readiness_selected(
                &DrcReadinessPolicy::default(),
                [Check::TestpointCoverageReadiness],
            )
            .unwrap();
        assert_eq!(
            readiness.test_coverage.records[0].status,
            hyperdrc::NativeTestCoverageStatus::InvalidPhysicalAccess
        );
    }

    /// A diameter just above zero can exceed the comparison budget. Keep the refusal
    /// distinct from the proved nonpositive case and withhold physical access.
    #[test]
    fn handoff_probe_order_retains_the_strict_receipt() {
        let mut intent = framed_probe();
        let tiny = (Real::e() + Real::one()).sin()
            - Real::e().sin() * Real::one().cos()
            - Real::e().cos() * Real::one().sin()
            + Real::new("1e-700".parse().unwrap());
        let PredicateOutcome::Unknown { needed, stage } =
            hyperlimit::compare_reals(&tiny, &Real::zero(), crate::PREDICATE_POLICY)
        else {
            panic!("expected unresolved diameter")
        };
        intent.access[0].probe_diameter = Some(tiny);
        let issues = intent.validate();
        let refusal = crate::TestIntentIssue::UndecidedProbeDiameter {
            access: "TP2".into(),
            needed,
            stage,
        };
        assert_eq!(issues.as_slice(), std::slice::from_ref(&refusal));
        let handoff = probe_handoff(&intent);
        assert_eq!(handoff.omissions, [DrcHandoffOmission::TestAccess(refusal)]);
        assert!(handoff.test_access[0].locations.is_empty());
        intent.access[0].probe_diameter = Some(Real::zero());
        assert_eq!(
            intent.validate(),
            [crate::TestIntentIssue::InvalidProbeDiameter("TP2".into())]
        );
    }

    /// An authored access may have exactly the generated scan claim's display text.
    /// The two records still need distinguishable identities for coverage replay.
    #[test]
    fn handoff_scan_claim_cannot_alias_authored_access() {
        let mut intent = framed_probe();
        let id = "boundary-scan:chain/circuit:board/net:BUS";
        intent.access[0].id = id.into();
        intent.boundary_scan_chains.push(crate::BoundaryScanChain {
            id: "chain".into(),
            devices: vec![],
            covered_targets: vec![intent.access[0].target.clone()],
            instruction_register_length: None,
        });
        intent.requirements[0].accepted_methods = vec![TestCoverageMethod::BoundaryScan {
            chain: "chain".into(),
        }];
        let handoff = probe_handoff(&intent);
        assert_eq!(handoff.test_access[0].id, id);
        assert_ne!(handoff.test_access[1].id, id);
        let coverage = native_testpoint_coverage(&handoff.test_requirements, &handoff.test_access);
        assert_eq!(
            coverage.report.records[0].claim_id.as_ref(),
            Some(&handoff.test_access[1].id)
        );
    }
}
