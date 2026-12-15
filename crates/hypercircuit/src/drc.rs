//! Direct handoff from retained PCB intent and materialized geometry to `hyperdrc`.
//!
//! This adapter preserves source/net identity and reports every currently
//! lossy policy conversion. It does not run DRC itself; callers choose the
//! relevant `hyperdrc` checks and release profile.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use csgrs::curve;
use hypercurve::{CurveRegion2, Point2 as CurvePoint2};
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
    BoardSide, Circuit, CircuitId, DesignForTestIntent, DesignIntent, DrillShape,
    FunctionalBindingTarget, FunctionalRole, FunctionalRoleAssignment, FunctionalRoleTarget,
    KeepoutScope, LandPatternGraphicPrimitive, LayerRole, MaterializedCopperIdentity, NetKind,
    PcbLayout, PcbMaterializationReport, Plating, ProcessLayerRole, QuantityDimension, Real,
    SemanticTarget, SourceSpan, StackupLayerKind, TestCoverageMethod,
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
    /// The DRC drill carrier requires a plating boolean.
    UnspecifiedDrillPlating(String),
    /// An exact per-layer copper union was blocked; individual features remain present.
    BlockedLayerUnion { layer: u16, blocker: String },
    /// An exact mask, paste, or legend union was blocked.
    BlockedProcessLayer {
        role: ProcessLayerRole,
        blocker: String,
    },
    /// Authored keepout could not become a certified profile.
    InvalidKeepoutGeometry(String),
    /// A courtyard primitive cannot currently become a closed placement envelope.
    UnsupportedCourtyardGraphic { instance: String, graphic: String },
    /// Courtyard/body polygons could not become one certified placement envelope.
    InvalidComponentEnvelope(String),
    /// A keepout or placement envelope failed construction with a retained cause.
    ProfileConstruction {
        source: String,
        error: csgrs::errors::ValidationError,
    },
    /// A placed component has neither a usable courtyard nor a body envelope.
    MissingComponentEnvelope(String),
    /// An impedance-controlled stackup has no dielectric layer to characterize.
    MissingDielectricLayer,
    /// An impedance-controlled dielectric layer has no retained material handle.
    MissingDielectricMaterial { layer: String },
    /// A PCB material property could not be certified from its HyperPhysics graph.
    UnresolvedDielectricProperty {
        layer: String,
        material: String,
        property: PcbDielectricProperty,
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
        property: PcbDielectricProperty,
        materials: Vec<String>,
    },
}

/// One certified mask, paste, or legend image handed directly to HyperDRC.
#[derive(Clone, Debug)]
pub struct DrcProcessLayer {
    /// Side/process role.
    pub role: ProcessLayerRole,
    /// Stable source label used in findings.
    pub name: String,
    /// Exact-aware union image.
    pub region: PcbRegion,
}

/// One certified copper-layer union used for process-to-copper checks.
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
    /// Source-addressable geometry in hyperdrc's stable parsed-board model.
    pub board: BoardModel,
    /// Physical stackup readiness input.
    pub stackup: StackupConfig,
    /// Net-class readiness inputs.
    pub net_classes: Vec<NetClassConfig>,
    /// Successful per-layer HyperPhysics dielectric resolutions and their sources.
    pub dielectric_material_evidence: Vec<DrcDielectricMaterialEvidence>,
    /// Certified copper unions for process-layer comparisons.
    pub copper_layers: Vec<DrcCopperLayerImage>,
    /// Certified mask, paste, and legend unions.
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
    /// Physical and nonphysical test coverage claims.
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
    /// Minimum routed-slot cutter width.
    pub minimum_route_width: Real,
    /// Minimum keepout/copper intersection area emitted in reports.
    pub minimum_keepout_report_area: Real,
    /// Minimum component-envelope intersection area emitted in reports.
    pub minimum_component_report_area: Real,
    /// Minimum mask-opening dimension.
    pub minimum_mask_opening: Real,
    /// Minimum spacing between mask openings.
    pub minimum_mask_spacing: Real,
    /// Largest permitted mask expansion beyond copper.
    pub maximum_mask_expansion: Real,
    /// Paste allowed beyond the corresponding surface copper image.
    pub paste_overhang_tolerance: Real,
    /// Minimum retained legend stroke width.
    pub minimum_silkscreen_width: Real,
    /// Clearance from legend/mask openings to the board profile.
    pub process_board_edge_clearance: Real,
    /// Minimum process-layer intersection area emitted in findings.
    pub minimum_process_report_area: Real,
    /// Optional selected copper layer names; empty means every layer.
    pub selected_layers: Vec<String>,
    /// Release disposition for HyperDRC's stable target-impedance check family.
    pub impedance_target_policy: ImpedanceTargetPolicy,
}

impl Default for DrcReadinessPolicy {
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

/// HyperDRC findings produced directly from a native hypercircuit handoff.
#[derive(Debug)]
pub struct HyperDrcReadinessReport {
    /// Source-addressable active findings from stackup, net and authoring checks.
    pub violations: Vec<Violation>,
    /// Explicit disposition for every check in HyperDRC's default registry.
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

impl HyperDrcReadinessReport {
    /// True when no release-blocking HyperDRC error was produced.
    pub fn is_release_clean(&self) -> bool {
        !self
            .violations
            .iter()
            .any(|violation| violation.severity == Severity::Error)
    }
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
    /// from source-attributed HyperPhysics graphs.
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
        for drill in &materialized.drills {
            let diameter = match &drill.shape {
                DrillShape::Round { diameter } => diameter.clone(),
                DrillShape::Slot { .. } => continue,
            };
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

        for image in &materialized.copper_layers {
            if let Some(blocker) = &image.blocker {
                omissions.push(DrcHandoffOmission::BlockedLayerUnion {
                    layer: image.layer.0,
                    blocker: blocker.clone(),
                });
            }
        }
        let copper_layers = materialized
            .copper_layers
            .iter()
            .filter_map(|image| {
                image.copper.as_ref().map(|copper| {
                    let name = routing_layer_name(layout, image.layer.0);
                    DrcCopperLayerImage {
                        layer: image.layer,
                        region: PcbRegion::new(
                            copper.clone(),
                            Some(LayerMetadata { name: name.clone() }),
                        ),
                        name,
                    }
                })
            })
            .collect::<Vec<_>>();
        let process_layers = materialized
            .process_layers
            .iter()
            .filter_map(|image| match &image.image {
                Some(profile) => {
                    let name = process_role_name(image.role).to_owned();
                    Some(DrcProcessLayer {
                        role: image.role,
                        region: PcbRegion::new(
                            profile.clone(),
                            Some(LayerMetadata { name: name.clone() }),
                        ),
                        name,
                    })
                }
                None => {
                    if let Some(blocker) = &image.blocker {
                        omissions.push(DrcHandoffOmission::BlockedProcessLayer {
                            role: image.role,
                            blocker: blocker.clone(),
                        });
                    }
                    None
                }
            })
            .collect::<Vec<_>>();
        let authored_slots = materialized
            .drills
            .iter()
            .filter_map(|drill| match &drill.shape {
                DrillShape::Round { .. } => None,
                DrillShape::Slot { start, end, width } => Some(AuthoredRoutedSlot {
                    source: drill.source.clone(),
                    start: [start.x.clone(), start.y.clone()],
                    end: [end.x.clone(), end.y.clone()],
                    width: width.clone(),
                    plated: drill.plating == Plating::Plated,
                }),
            })
            .collect();
        let authored_keepouts = layout
            .keepouts
            .iter()
            .filter_map(|keepout| {
                let profile = match curve::polygon_points(
                    &keepout
                        .boundary
                        .iter()
                        .map(|point| CurvePoint2::new(point.x.clone(), point.y.clone()))
                        .collect::<Vec<_>>(),
                ) {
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

        let resolved_net_classes = layout
            .rules
            .resolve_net_classes()
            .expect("validated layout has resolvable net classes");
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
    /// qualified target IDs. Positions pass through without frame conversion.
    /// Probe dimensions and fixture constraints remain in the original test plan.
    ///
    /// This is the preferred release-path constructor. Supplying no intent is
    /// valid for designs authored directly against the core circuit API.
    pub fn from_materialization_with_context(
        layout: &PcbLayout,
        materialized: &PcbMaterializationReport,
        circuit: &Circuit,
        materials: &PcbMaterialPropertyLibrary,
        intent: Option<&DesignIntent>,
        test_intent: Option<&DesignForTestIntent>,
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
            let mut test_access = test_intent
                .access
                .iter()
                .map(|access| NativeTestAccess {
                    id: access.id.clone(),
                    target: access.target.stable_id(),
                    method: native_test_method(&access.method),
                    locations: access
                        .position
                        .as_ref()
                        .map(|point| vec![[point.x.clone(), point.y.clone()]])
                        .unwrap_or_default(),
                    subject: Some(FindingSubject {
                        kind: "test-access".into(),
                        id: access.id.clone(),
                        source: None,
                    }),
                })
                .collect::<Vec<_>>();
            test_access.extend(test_intent.boundary_scan_chains.iter().flat_map(|chain| {
                chain.covered_targets.iter().map(|target| NativeTestAccess {
                    id: format!(
                        "boundary-scan:{}/{}",
                        crate::identity::identity_segment(&chain.id),
                        target.stable_id()
                    ),
                    target: target.stable_id(),
                    method: NativeTestCoverageMethod::BoundaryScan(chain.id.clone()),
                    locations: Vec::new(),
                    subject: Some(FindingSubject {
                        kind: "boundary-scan-chain".into(),
                        id: chain.id.clone(),
                        source: None,
                    }),
                })
            }));
            handoff.test_access = test_access;
        }
        handoff
    }

    /// Runs HyperDRC's native stackup/net-class and authored-intent checks.
    pub fn run_readiness(&self, policy: &DrcReadinessPolicy) -> HyperDrcReadinessReport {
        self.run_readiness_selected(policy, default_checks().iter().copied())
    }

    /// Runs an explicit subset of the shared HyperDRC registry.
    ///
    /// This is primarily useful for profiling and fault isolation. Production
    /// release code should normally use [`Self::run_readiness`], which always
    /// selects the complete default registry.
    pub fn run_readiness_selected(
        &self,
        policy: &DrcReadinessPolicy,
        checks: impl IntoIterator<Item = Check>,
    ) -> HyperDrcReadinessReport {
        let boards = std::slice::from_ref(&self.board);
        let profile = &policy.capability_profile;
        let profile_digest = profile
            .digest()
            .expect("validated capability profiles are infallibly serializable");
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
                        for process in self.mask_layers() {
                            if let Some(copper) = self.surface_copper(process.role) {
                                let feature_regiones = self
                                    .board
                                    .copper
                                    .iter()
                                    .filter(|feature| feature.layer == copper.name)
                                    .map(|feature| &feature.region)
                                    .collect::<Vec<_>>();
                                violations.extend(solder_mask_expansion_from_features(
                                    &copper.name,
                                    &copper.region,
                                    &feature_regiones,
                                    &process.name,
                                    &process.region,
                                    &policy.maximum_mask_expansion,
                                    &policy.minimum_process_report_area,
                                ));
                            }
                        }
                    }
                    Check::PasteOverhang => {
                        for process in self.paste_layers() {
                            if let Some(copper) = self.surface_copper(process.role) {
                                let feature_regiones = self
                                    .board
                                    .copper
                                    .iter()
                                    .filter(|feature| feature.layer == copper.name)
                                    .map(|feature| &feature.region)
                                    .collect::<Vec<_>>();
                                violations.extend(paste_overhang_from_features(
                                    &process.name,
                                    &process.region,
                                    &copper.name,
                                    &copper.region,
                                    &feature_regiones,
                                    &policy.paste_overhang_tolerance,
                                    &policy.minimum_process_report_area,
                                ));
                            }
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
                            if let Some(mask) = self.side_process_layer(process.role, true) {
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
                Ok(CheckRunDisposition::Executed)
            })
            .expect("native readiness check adapter is infallible");
        let evidence_context = EvidenceContext {
            release_digest: None,
            policy_digest: Some(profile_digest.clone()),
        };
        for violation in &mut violations {
            violation.bind_evidence_context(&evidence_context);
        }
        let mut promoted_impedance_findings = 0;
        if policy.impedance_target_policy == ImpedanceTargetPolicy::ReleaseBlocking {
            for violation in &mut violations {
                if violation.check == NET_IMPEDANCE_TARGET_READINESS_CHECK
                    && violation.severity != Severity::Error
                {
                    violation.severity = Severity::Error;
                    promoted_impedance_findings += 1;
                }
            }
        }
        HyperDrcReadinessReport {
            violations,
            coverage,
            test_coverage,
            capability_profile_id: profile.id.clone(),
            capability_profile_revision: profile.revision.clone(),
            capability_profile_digest: profile_digest,
            impedance_target_policy: policy.impedance_target_policy,
            promoted_impedance_findings,
        }
    }

    fn mask_layers(&self) -> impl Iterator<Item = &DrcProcessLayer> {
        self.process_layers.iter().filter(|process| {
            matches!(
                process.role,
                ProcessLayerRole::FrontSolderMask | ProcessLayerRole::BackSolderMask
            )
        })
    }

    fn paste_layers(&self) -> impl Iterator<Item = &DrcProcessLayer> {
        self.process_layers.iter().filter(|process| {
            matches!(
                process.role,
                ProcessLayerRole::FrontPaste | ProcessLayerRole::BackPaste
            )
        })
    }

    fn silkscreen_layers(&self) -> impl Iterator<Item = &DrcProcessLayer> {
        self.process_layers.iter().filter(|process| {
            matches!(
                process.role,
                ProcessLayerRole::FrontSilkscreen | ProcessLayerRole::BackSilkscreen
            )
        })
    }

    fn surface_copper(&self, role: ProcessLayerRole) -> Option<&DrcCopperLayerImage> {
        match role {
            ProcessLayerRole::FrontSolderMask
            | ProcessLayerRole::FrontPaste
            | ProcessLayerRole::FrontSilkscreen => self.copper_layers.first(),
            ProcessLayerRole::BackSolderMask
            | ProcessLayerRole::BackPaste
            | ProcessLayerRole::BackSilkscreen => self.copper_layers.last(),
        }
    }

    fn side_process_layer(
        &self,
        role: ProcessLayerRole,
        solder_mask: bool,
    ) -> Option<&DrcProcessLayer> {
        let wanted = match (role, solder_mask) {
            (
                ProcessLayerRole::FrontSolderMask
                | ProcessLayerRole::FrontPaste
                | ProcessLayerRole::FrontSilkscreen,
                true,
            ) => ProcessLayerRole::FrontSolderMask,
            (
                ProcessLayerRole::BackSolderMask
                | ProcessLayerRole::BackPaste
                | ProcessLayerRole::BackSilkscreen,
                true,
            ) => ProcessLayerRole::BackSolderMask,
            _ => return None,
        };
        self.process_layers
            .iter()
            .find(|layer| layer.role == wanted)
    }
}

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

fn authored_functional_role(
    circuit: &Circuit,
    materialized: &PcbMaterializationReport,
    intent: &DesignIntent,
    assignment: &FunctionalRoleAssignment,
) -> Option<AuthoredFunctionalRole> {
    if role_target_circuit(&assignment.target) != &circuit.id {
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
                name: canonical_role_binding(&binding.name).into(),
                net: match &binding.target {
                    FunctionalBindingTarget::Net { net, .. } => Some(net.as_str().to_owned()),
                    FunctionalBindingTarget::Pin {
                        circuit: target_circuit,
                        instance,
                        pin,
                    } => circuit_instance_pin_net(target_circuit, instance, pin, circuit),
                },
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

fn circuit_instance_pin_net(
    target_circuit: &CircuitId,
    instance: &crate::CircuitInstanceId,
    pin: &crate::PinRef,
    circuit: &Circuit,
) -> Option<String> {
    (target_circuit == &circuit.id)
        .then(|| {
            circuit
                .instances
                .iter()
                .find(|candidate| candidate.id == *instance)?
                .pins
                .iter()
                .find(|binding| binding.pin == *pin)
                .map(|binding| binding.net.as_str().to_owned())
        })
        .flatten()
}

fn role_target_circuit(target: &FunctionalRoleTarget) -> &CircuitId {
    match target {
        FunctionalRoleTarget::Circuit(circuit)
        | FunctionalRoleTarget::Instance { circuit, .. }
        | FunctionalRoleTarget::Subcircuit { circuit, .. } => circuit,
    }
}

fn role_subject_id(target: &FunctionalRoleTarget) -> String {
    match target {
        FunctionalRoleTarget::Circuit(circuit) => circuit.as_str().to_owned(),
        FunctionalRoleTarget::Instance { instance, .. } => instance.as_str().to_owned(),
        FunctionalRoleTarget::Subcircuit { instance, .. } => instance.as_str().to_owned(),
    }
}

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

fn binding_subject_id(target: &FunctionalBindingTarget) -> String {
    match target {
        FunctionalBindingTarget::Net { net, .. } => net.as_str().to_owned(),
        FunctionalBindingTarget::Pin { instance, pin, .. } => {
            format!("{}:{}", instance.as_str(), pin.as_str())
        }
    }
}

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

fn canonical_role_binding(name: &str) -> &str {
    match name {
        "gnd" | "ground" | "ref" => "reference",
        "of" => "target",
        "in" | "vin" | "sig_in" | "line" => "input",
        "out" | "vout" | "sig_out" | "load" => "output",
        other => other,
    }
}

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
    let courtyard_graphics = pattern
        .graphics
        .iter()
        .filter(|graphic| graphic.layer == LayerRole::Courtyard)
        .collect::<Vec<_>>();
    let mut courtyard_complete = true;
    let mut courtyard_profiles = Vec::new();
    for graphic in &courtyard_graphics {
        let LandPatternGraphicPrimitive::Polygon { vertices, .. } = &graphic.primitive else {
            courtyard_complete = false;
            omissions.push(DrcHandoffOmission::UnsupportedCourtyardGraphic {
                instance: placement.instance.as_str().to_owned(),
                graphic: graphic.id.as_str().to_owned(),
            });
            continue;
        };
        let profile = match placed_polygon(vertices, placement) {
            Ok(profile) => profile,
            Err(error) => {
                courtyard_complete = false;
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
            courtyard_complete = false;
            omissions.push(DrcHandoffOmission::InvalidComponentEnvelope(format!(
                "courtyard:{}:{}",
                placement.instance.as_str(),
                graphic.id.as_str()
            )));
        } else {
            courtyard_profiles.push(profile);
        }
    }
    if !courtyard_graphics.is_empty() && courtyard_complete {
        match union_component_profiles(courtyard_profiles) {
            Ok(Some(profile)) => {
                return Some(authored_component(
                    placement,
                    profile,
                    AuthoredComponentEnvelopeKind::Courtyard,
                ));
            }
            Ok(None) => {}
            Err(error) => omissions.push(DrcHandoffOmission::InvalidComponentEnvelope(format!(
                "courtyard:{}:{error}",
                placement.instance.as_str()
            ))),
        }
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
            _ => {}
        }
        omissions.push(DrcHandoffOmission::InvalidComponentEnvelope(format!(
            "body:{}",
            placement.instance.as_str()
        )));
    }
    omissions.push(DrcHandoffOmission::MissingComponentEnvelope(
        placement.instance.as_str().to_owned(),
    ));
    None
}

fn placed_polygon(
    vertices: &[hyperlattice::Point2],
    placement: &crate::PcbPlacement,
) -> Result<CurveRegion2, csgrs::errors::ValidationError> {
    curve::polygon_points(
        &vertices
            .iter()
            .map(|point| {
                let point = placement.transform_point(point);
                CurvePoint2::new(point.x, point.y)
            })
            .collect::<Vec<_>>(),
    )
}

fn union_component_profiles(profiles: Vec<CurveRegion2>) -> Result<Option<CurveRegion2>, String> {
    let mut profiles = profiles.into_iter();
    let Some(mut combined) = profiles.next() else {
        return Ok(None);
    };
    for profile in profiles {
        combined = combined
            .boolean_region(&profile, hypercurve::BooleanOp::Union)
            .map_err(|error| format!("{error:?}"))?;
    }
    Ok(Some(combined))
}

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
    use crate::{BoardId, BoardOutline, NetClass, NetClassId, NetId, PcbStackup, StackupLayer};

    /// Construct exact fixture dimensions and material constants from an integer ratio with a
    /// nonzero denominator.
    fn exact_ratio(numerator: i64, denominator: i64) -> Real {
        (Real::from(numerator) / Real::from(denominator)).expect("nonzero denominator")
    }

    /// An empty polygon must retain its insufficient-vertices error and invalid-input
    /// classification. Check that a subsequent unit polygon still has unit area.
    #[test]
    fn placed_polygon_retains_constructor_failure_instead_of_an_empty_envelope() {
        let placement = crate::PcbPlacement {
            instance: crate::CircuitInstanceId::new("U1").unwrap(),
            land_pattern: crate::LandPatternId::new("test").unwrap(),
            position: Point2::origin(),
            rotation_degrees: Real::zero(),
            side: crate::BoardSide::Front,
        };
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
            board: BoardModel {
                source: "impedance-board".into(),
                copper: vec![CopperFeature {
                    layer: "F.Cu".into(),
                    net: Some("RF".into()),
                    kind: CopperKind::Segment,
                    region: PcbRegion::new(
                        curve::rectangle(exact_ratio(8, 100), Real::one())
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
        let report = handoff.run_readiness(&DrcReadinessPolicy::default());
        assert!(report.violations.iter().any(|violation| {
            violation.check == NET_IMPEDANCE_TARGET_READINESS_CHECK
                && violation.severity == Severity::Error
                && violation.message.as_deref().is_some_and(|message| {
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

        let advisory = handoff.run_readiness(&DrcReadinessPolicy {
            impedance_target_policy: ImpedanceTargetPolicy::Advisory,
            ..DrcReadinessPolicy::default()
        });
        assert!(advisory.is_release_clean());
        assert_eq!(advisory.promoted_impedance_findings, 0);
        assert!(advisory.violations.iter().any(|violation| {
            violation.check == NET_IMPEDANCE_TARGET_READINESS_CHECK
                && violation.severity == Severity::Warning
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
        use crate::{CircuitId, TestAccess, TestRequirement, TestTarget};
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
}
