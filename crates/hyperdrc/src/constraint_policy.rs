//! Config structures for stackup and net-class readiness policy.
//!
//! Omitted configuration fields use their type defaults. Optional scalar
//! fields accept JSON numbers or null. Raw numeric tokens retain their
//! decimal values, while a prebuilt JSON value can supply only its stored
//! digits. Quoted numbers and unknown enum spellings fail deserialization.
//! Deserialization alone does not validate physical ranges or resolve
//! inheritance. See [`crate::checks::stackup_readiness`] and
//! [`crate::checks::net_constraint_readiness`] for the review passes.

use crate::Scalar;
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Deserialize, Default)]
#[serde(default)]
/// Declared board construction and release metadata. A supplied empty
/// section still receives process checks. Missing values carry no implied
/// electrical or fabrication approval.
pub struct StackupConfig {
    /// Expected number of copper layers. Compare with nonempty configured and parsed layer sets.
    pub copper_layer_count: Option<usize>,
    /// Finished board thickness in millimeters, checked against the selected profile.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub finished_thickness: Option<Scalar>,
    /// Only `Some(true)` enables trace estimates and requires Dk and loss metadata.
    pub impedance_controlled: Option<bool>,
    /// Laminate family for release review. Blank text triggers a warning.
    pub material_family: Option<String>,
    /// Positive relative permittivity shared by modeled layers. Pair estimates require 1 through 18.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub material_dielectric_constant: Option<Scalar>,
    /// Nonnegative dissipation factor for material review. The static model omits losses.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub material_loss_tangent: Option<Scalar>,
    /// Glass transition temperature in degrees Celsius for comparison with a profile minimum.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub material_tg_c: Option<Scalar>,
    /// Finish selection for process and planarity review.
    pub surface_finish: Option<SurfaceFinish>,
    /// Mask application process. Missing or blank values prompt review.
    pub soldermask_process: Option<String>,
    /// Mask color for process review. It does not affect the impedance model.
    pub soldermask_color: Option<String>,
    /// Free-form acceptance class. The presence check does not establish IPC compliance.
    pub target_ipc_class: Option<String>,
    /// Profile key, trimmed and ASCII case-folded for built-in lookup. Custom limits can stand alone.
    pub fabricator_profile: Option<String>,
    /// Field-by-field replacements for fabrication limits and quote thresholds.
    pub fabrication_capability: FabricationCapabilityConfig,
    /// Physical sequence through the board. Adjacent copper entries determine the reference spacing.
    pub layers: Vec<StackupLayerConfig>,
}

#[derive(Clone, Debug, Deserialize, Serialize, Default, PartialEq)]
#[serde(default)]
/// Optional overrides for the selected fabrication profile. Each supplied
/// field replaces its built-in counterpart. Without a recognized profile,
/// only explicit limits apply. The stackup pass warns on strict excursions
/// when both operands are present. Preferred and quote thresholds describe
/// review triggers within service limits. These are screening values, not
/// current supplier guarantees.
pub struct FabricationCapabilityConfig {
    /// Lower service limit for finished board thickness in millimeters.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_finished_thickness: Option<Scalar>,
    /// Warn below this preferred finished thickness in millimeters within the lower service bound.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub preferred_min_finished_thickness: Option<Scalar>,
    /// Warn above this preferred finished thickness in millimeters within the upper service bound.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub preferred_max_finished_thickness: Option<Scalar>,
    /// Upper service limit for finished board thickness in millimeters.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub max_finished_thickness: Option<Scalar>,
    /// Maximum count of listed copper entries for the selected service.
    pub max_copper_layers: Option<usize>,
    /// Warn above this preferred copper count within the service maximum.
    pub preferred_max_copper_layers: Option<usize>,
    /// Flag a quote review above this listed copper count within the service maximum.
    pub cost_escalation_copper_layers: Option<usize>,
    /// Minimum weight per copper layer in ounces per square foot.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_copper_weight_oz: Option<Scalar>,
    /// Preferred lower weight per copper layer in ounces per square foot.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub preferred_min_copper_weight_oz: Option<Scalar>,
    /// Preferred upper weight per copper layer in ounces per square foot.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub preferred_max_copper_weight_oz: Option<Scalar>,
    /// Flag weights above this many ounces per square foot for quote review.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub cost_escalation_copper_weight_oz: Option<Scalar>,
    /// Maximum weight per copper layer in ounces per square foot.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub max_copper_weight_oz: Option<Scalar>,
    /// Minimum individual core, prepreg or dielectric thickness in millimeters.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_dielectric_thickness: Option<Scalar>,
    /// Preferred minimum insulating layer thickness in millimeters.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub preferred_min_dielectric_thickness: Option<Scalar>,
    /// Flag individual insulating layers thinner than this many millimeters for quote review.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub cost_escalation_min_dielectric_thickness: Option<Scalar>,
    /// Lower bound on the declared relative permittivity.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_dielectric_constant: Option<Scalar>,
    /// Upper bound on the declared relative permittivity.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub max_dielectric_constant: Option<Scalar>,
    /// Upper bound on the dimensionless dielectric loss tangent.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub max_loss_tangent: Option<Scalar>,
    /// Minimum glass transition temperature in degrees Celsius.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_tg_c: Option<Scalar>,
}

#[derive(Clone, Debug, Deserialize, Default)]
#[serde(default)]
/// One row in stack order. Set the metadata appropriate to its kind.
/// Copper weight does not enter the zero-thickness impedance equations.
pub struct StackupLayerConfig {
    /// Layer label. Stackup review checks exact copper names against parsed layers.
    /// Estimation requires a unique nonblank match after trimming.
    pub name: String,
    /// Role used to identify conductors and sum intervening insulating thicknesses.
    pub kind: StackupLayerKind,
    /// Copper weight in ounces per square foot. Missing copper weights prompt review.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub copper_weight_oz: Option<Scalar>,
    /// Thickness in millimeters for a dielectric, core or prepreg. Each contributing
    /// layer between modeled conductors needs a positive value.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub dielectric_thickness: Option<Scalar>,
}

#[derive(Copy, Clone, Debug, Deserialize, Default, Eq, PartialEq)]
#[serde(rename_all = "kebab-case")]
/// Physical role of a stack entry, in kebab-case in JSON. An omitted
/// kind defaults to [`Other`](Self::Other).
pub enum StackupLayerKind {
    /// Conductor that can serve as a signal or assumed reference plane.
    Copper,
    /// General insulating layer contributing to dielectric spacing.
    Dielectric,
    /// Protective mask excluded from the static impedance model.
    SolderMask,
    /// Legend layer excluded from conductor and spacing counts.
    Silkscreen,
    /// Rigid insulating core contributing to dielectric spacing.
    Core,
    /// Bonding dielectric contributing to the cured stack spacing.
    Prepreg,
    #[default]
    /// Unclassified layer excluded from conductor and spacing counts.
    Other,
}

#[derive(Copy, Clone, Debug, Deserialize, Eq, PartialEq)]
#[serde(rename_all = "kebab-case")]
/// Specified surface process, in kebab-case in JSON. Either HASL
/// choice triggers planarity review on a controlled-impedance stack.
pub enum SurfaceFinish {
    /// Hot air solder leveling.
    Hasl,
    /// Lead-free hot air solder leveling.
    LeadFreeHasl,
    /// Electroless nickel with immersion gold.
    Enig,
    /// Electroless nickel and palladium with immersion gold.
    Enepig,
    /// Organic solderability preservative.
    Osp,
    /// Immersion silver coating.
    ImmersionSilver,
    /// Immersion tin coating.
    ImmersionTin,
    /// Hard gold contact finish.
    HardGold,
    /// Explicitly specified finish outside the named processes.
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
    /// Case-sensitive parent names in precedence order after trimming.
    /// Explicit values win, followed by the first available default. Missing
    /// parents and links within a cycle warn and supply no defaults. Parents
    /// outside the cycle remain eligible for the member that names them.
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
    /// Maximum distinct selected layers used by each matched net in this class.
    pub max_layer_count: Option<usize>,
    /// Minimum parsed via entries per matched net when it spans multiple selected layers.
    pub min_via_count: Option<usize>,
    /// Independently warn for a positive shorter envelope span below this many millimeters.
    /// The screen does not calculate current capacity or temperature rise.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_current_width: Option<Scalar>,
    /// Additional lower bound on the cross-net gap. The greatest matching clearance governs.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_voltage_clearance: Option<Scalar>,
    /// Require a reference-like zone on at least one shared selected layer.
    /// This name and layer check does not establish a continuous return path.
    pub requires_reference_plane: Option<bool>,
    /// Require target and tolerance review for matched nets. Explicit `false` overrides inheritance.
    pub requires_impedance_control: Option<bool>,
    /// Positive target in ohms for a single trace or the whole differential pair.
    /// Member classes must agree on both settings for a coupled estimate.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub target_impedance_ohms: Option<Scalar>,
    /// Positive absolute tolerance in ohms. A decided deviation equal to this limit passes.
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
    /// Maximum parsed via entries per matched net over the selected layers.
    pub max_via_count: Option<usize>,
    /// Preferred shorter land span in millimeters for a via matched to a plated drill.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub preferred_via_land_diameter: Option<Scalar>,
    /// Preferred finished hole diameter in millimeters for that matched drill.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub preferred_via_drill_diameter: Option<Scalar>,
    /// Style label used in diameter warnings. No construction type is inferred.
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
