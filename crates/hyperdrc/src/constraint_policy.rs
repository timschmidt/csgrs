//! Config structures for stackup and net-class readiness policy.
//!
//! These types are deserialized from the JSON rule deck and interpreted by the
//! constraint checks. Keeping them outside `config.rs` makes the config loader
//! easier to scan while keeping electrical/manufacturing policy fields together.

use crate::Scalar;
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Deserialize, Default)]
#[serde(default)]
/// Public data model for `StackupConfig`.
pub struct StackupConfig {
    /// Field `copper_layer_count`.
    pub copper_layer_count: Option<usize>,
    /// Field `finished_thickness`.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub finished_thickness: Option<Scalar>,
    /// Field `impedance_controlled`.
    pub impedance_controlled: Option<bool>,
    /// Field `material_family`.
    pub material_family: Option<String>,
    /// Field `material_dielectric_constant`.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub material_dielectric_constant: Option<Scalar>,
    /// Field `material_loss_tangent`.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub material_loss_tangent: Option<Scalar>,
    /// Field `material_tg_c`.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub material_tg_c: Option<Scalar>,
    /// Field `surface_finish`.
    pub surface_finish: Option<SurfaceFinish>,
    /// Field `soldermask_process`.
    pub soldermask_process: Option<String>,
    /// Field `soldermask_color`.
    pub soldermask_color: Option<String>,
    /// Field `target_ipc_class`.
    pub target_ipc_class: Option<String>,
    /// Field `fabricator_profile`.
    pub fabricator_profile: Option<String>,
    /// Field `fabrication_capability`.
    pub fabrication_capability: FabricationCapabilityConfig,
    /// Field `layers`.
    pub layers: Vec<StackupLayerConfig>,
}

#[derive(Clone, Debug, Deserialize, Serialize, Default, PartialEq)]
#[serde(default)]
/// Public data model for `FabricationCapabilityConfig`.
pub struct FabricationCapabilityConfig {
    /// Field `min_finished_thickness`.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_finished_thickness: Option<Scalar>,
    /// Field `preferred_min_finished_thickness`.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub preferred_min_finished_thickness: Option<Scalar>,
    /// Field `preferred_max_finished_thickness`.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub preferred_max_finished_thickness: Option<Scalar>,
    /// Field `max_finished_thickness`.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub max_finished_thickness: Option<Scalar>,
    /// Field `max_copper_layers`.
    pub max_copper_layers: Option<usize>,
    /// Field `preferred_max_copper_layers`.
    pub preferred_max_copper_layers: Option<usize>,
    /// Field `cost_escalation_copper_layers`.
    pub cost_escalation_copper_layers: Option<usize>,
    /// Field `min_copper_weight_oz`.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_copper_weight_oz: Option<Scalar>,
    /// Field `preferred_min_copper_weight_oz`.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub preferred_min_copper_weight_oz: Option<Scalar>,
    /// Field `preferred_max_copper_weight_oz`.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub preferred_max_copper_weight_oz: Option<Scalar>,
    /// Field `cost_escalation_copper_weight_oz`.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub cost_escalation_copper_weight_oz: Option<Scalar>,
    /// Field `max_copper_weight_oz`.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub max_copper_weight_oz: Option<Scalar>,
    /// Field `min_dielectric_thickness`.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_dielectric_thickness: Option<Scalar>,
    /// Field `preferred_min_dielectric_thickness`.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub preferred_min_dielectric_thickness: Option<Scalar>,
    /// Field `cost_escalation_min_dielectric_thickness`.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub cost_escalation_min_dielectric_thickness: Option<Scalar>,
    /// Field `min_dielectric_constant`.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_dielectric_constant: Option<Scalar>,
    /// Field `max_dielectric_constant`.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub max_dielectric_constant: Option<Scalar>,
    /// Field `max_loss_tangent`.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub max_loss_tangent: Option<Scalar>,
    /// Field `min_tg_c`.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_tg_c: Option<Scalar>,
}

#[derive(Clone, Debug, Deserialize, Default)]
#[serde(default)]
/// Public data model for `StackupLayerConfig`.
pub struct StackupLayerConfig {
    /// Field `name`.
    pub name: String,
    /// Field `kind`.
    pub kind: StackupLayerKind,
    /// Field `copper_weight_oz`.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub copper_weight_oz: Option<Scalar>,
    /// Field `dielectric_thickness`.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub dielectric_thickness: Option<Scalar>,
}

#[derive(Copy, Clone, Debug, Deserialize, Default, Eq, PartialEq)]
#[serde(rename_all = "kebab-case")]
/// Public enumeration for `StackupLayerKind`.
pub enum StackupLayerKind {
    /// Variant `Copper`.
    Copper,
    /// Variant `Dielectric`.
    Dielectric,
    /// Variant `SolderMask`.
    SolderMask,
    /// Variant `Silkscreen`.
    Silkscreen,
    /// Variant `Core`.
    Core,
    /// Variant `Prepreg`.
    Prepreg,
    #[default]
    /// Variant `Other`.
    Other,
}

#[derive(Copy, Clone, Debug, Deserialize, Eq, PartialEq)]
#[serde(rename_all = "kebab-case")]
/// Public enumeration for `SurfaceFinish`.
pub enum SurfaceFinish {
    /// Variant `Hasl`.
    Hasl,
    /// Variant `LeadFreeHasl`.
    LeadFreeHasl,
    /// Variant `Enig`.
    Enig,
    /// Variant `Enepig`.
    Enepig,
    /// Variant `Osp`.
    Osp,
    /// Variant `ImmersionSilver`.
    ImmersionSilver,
    /// Variant `ImmersionTin`.
    ImmersionTin,
    /// Variant `HardGold`.
    HardGold,
    /// Variant `Other`.
    Other,
}

#[derive(Clone, Debug, Deserialize, Default)]
#[serde(default)]
/// Select copper by net name and optional anchor windows, then apply the
/// class's configured constraints. Multiple classes may select one feature.
/// Unset constraints can inherit defaults from named parents. Selectors stay
/// local, so a class without net selectors can supply defaults without
/// matching any feature directly.
pub struct NetClassConfig {
    /// Name used by inheritance and diagnostics. For repeated nonblank names the last declaration supplies inherited values.
    pub name: String,
    /// Parent names in precedence order. A child value overrides inherited defaults.
    pub extends: Vec<String>,
    /// Exact case-sensitive names. A literal or pattern match is sufficient.
    pub nets: Vec<String>,
    /// Case-sensitive selectors. Only the first `*` separates an independent
    /// prefix and suffix test. The two ends can overlap. Later stars are literal.
    pub net_patterns: Vec<String>,
    /// Optional closed windows in board coordinates. A hit in any window suffices.
    pub regions: Vec<NetClassRegionConfig>,
    /// Report an error for a positive shorter envelope span below this many millimeters.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_width: Option<Scalar>,
    /// Minimum native boundary gap in millimeters for different named nets on one layer.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_clearance: Option<Scalar>,
    /// Field `max_layer_count`.
    pub max_layer_count: Option<usize>,
    /// Field `min_via_count`.
    pub min_via_count: Option<usize>,
    /// Independently warn for a positive shorter envelope span below this many millimeters.
    /// The screen does not calculate current capacity or temperature rise.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_current_width: Option<Scalar>,
    /// Additional lower bound on the cross-net gap. The greatest matching clearance governs.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_voltage_clearance: Option<Scalar>,
    /// Field `requires_reference_plane`.
    pub requires_reference_plane: Option<bool>,
    /// Field `requires_impedance_control`.
    pub requires_impedance_control: Option<bool>,
    /// Field `target_impedance_ohms`.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub target_impedance_ohms: Option<Scalar>,
    /// Field `impedance_tolerance_ohms`.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub impedance_tolerance_ohms: Option<Scalar>,
    /// Group matching features by this exact pair label when a role is also supplied.
    pub differential_pair: Option<String>,
    /// Assign the matching copper to one side of the named pair.
    pub differential_role: Option<DifferentialRole>,
    /// Report same-layer non-via side gaps below the greatest applicable minimum in millimeters.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_pair_spacing: Option<Scalar>,
    /// Warn if the nearest comparable same-layer non-via gap exceeds the smallest applicable maximum in millimeters.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub max_pair_spacing: Option<Scalar>,
    /// Warn above this sum of segment length proxies for one net in this class,
    /// in millimeters. Each segment supplies its longest exterior chord or, without
    /// a native line/arc view, its longer envelope span.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub max_length: Option<Scalar>,
    /// Upper bound in millimeters on the absolute difference of the two segment
    /// proxy sums. A limit on either side covers both. The smallest applicable
    /// limit governs and a segment counts once per pair and role.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub max_pair_skew: Option<Scalar>,
    /// Field `max_via_count`.
    pub max_via_count: Option<usize>,
    /// Preferred copper land diameter for vias used by this class.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub preferred_via_land_diameter: Option<Scalar>,
    /// Preferred finished drill diameter for vias used by this class.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub preferred_via_drill_diameter: Option<Scalar>,
    /// Source-authored name of the preferred via construction.
    pub preferred_via_style: Option<String>,
}

#[derive(Clone, Debug, Deserialize, Default)]
#[serde(default)]
/// A closed rectangular filter on a feature's native XY anchor. All four
/// coordinates are required in board millimeters. Equal limits are valid.
/// Missing or reversed limits produce a configuration warning and no match.
/// Undecided bound comparisons retain geometry uncertainty.
pub struct NetClassRegionConfig {
    /// Diagnostic label. Blank names fall back to a zero-based window index.
    pub name: String,
    /// Inclusive left edge.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_x: Option<Scalar>,
    /// Inclusive lower edge.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_y: Option<Scalar>,
    /// Inclusive right edge.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub max_x: Option<Scalar>,
    /// Inclusive upper edge.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub max_y: Option<Scalar>,
    /// Restrict to these layer names after trimming each selector. Empty includes all layers.
    pub layers: Vec<String>,
}

#[derive(Copy, Clone, Debug, Deserialize, Eq, PartialEq)]
#[serde(rename_all = "kebab-case")]
/// Side of a differential pair used to group copper for comparison.
pub enum DifferentialRole {
    /// Positive signal conductor.
    Positive,
    /// Negative signal conductor.
    Negative,
}
