//! Rule deck loading and effective threshold resolution.
//!
//! [`RuleConfig`] keeps optional JSON values separate from command-line
//! [`RuleOverrides`]. [`effective_rules`] selects thresholds, derives assembly
//! defaults and resolves package requirements. Layer filters, stackup and
//! net classes stay on the input deck for their respective checks.
//!
//! Distances use millimeters and areas use square millimeters. Ratios
//! are dimensionless. Selection preserves supplied signs and ordering,
//! including reversed bounds. Each consuming rule defines applicability,
//! strictness and the effect of zero or negative values.

use std::path::Path;

use anyhow::{Context, Result};
use serde::Deserialize;

use crate::Scalar;
use crate::assembly_policy::{
    AssemblyBaseRules, AssemblyPolicyConfig, AssemblyProfile, AssemblyRules,
};
use crate::constraint_policy::{NetClassConfig, StackupConfig};
use crate::package_policy::{
    ArtifactRequirements, ArtifactRequirementsConfig, LayerRequirements, LayerRequirementsConfig,
    PackageProfile,
};

/// Take the override first, cloning the deck scalar only when needed.
/// Parse the trusted fallback literal from its spelling so the default
/// never passes through a binary floating-point constant.
macro_rules! pick {
    ($override_value:expr, $config_value:expr, $default_value:literal $(,)?) => {
        $override_value
            .or_else(|| $config_value.clone())
            .unwrap_or_else(|| crate::scalar::scalar(stringify!($default_value)))
    };
}

#[derive(Clone, Debug, Deserialize, Default)]
#[serde(default)]
/// Optional rules and manufacturing policies loaded before command-line overrides.
///
/// Use [`RuleConfig::load`] or deserialize JSON text directly to retain exact
/// numeric thresholds. A pre-parsed JSON tree can already have lost digits.
/// Omitted or null scalar fields defer to built-in values. Quoted numbers
/// fail deserialization. Unknown keys are ignored, including misspellings.
/// See [`EffectiveRules`] for the defaults and units.
pub struct RuleConfig {
    /// Signed offset applied to each mask island for overlap review, in mm.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub keepout: Option<Scalar>,
    /// General edge and layer clearance in mm.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub clearance: Option<Scalar>,
    /// Signed copper offset in mm for paste overhang.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub paste_tolerance: Option<Scalar>,
    /// Lower inclusive ratio of paste aperture union area to copper area.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_paste_area_ratio: Option<Scalar>,
    /// Upper inclusive paste-to-copper area ratio.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub max_paste_area_ratio: Option<Scalar>,
    /// Lower inclusive ratio of mask opening union area to copper area.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_solder_mask_opening_area_ratio: Option<Scalar>,
    /// Upper inclusive mask-to-copper area ratio.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub max_solder_mask_opening_area_ratio: Option<Scalar>,
    /// Stencil thickness in mm.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub stencil_thickness: Option<Scalar>,
    /// Minimum ratio of aperture area to estimated stencil wall area.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_stencil_area_ratio: Option<Scalar>,
    /// Minimum feature width in mm.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_width: Option<Scalar>,
    /// Mask sliver, opening width and opening spacing threshold in mm.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_mask_width: Option<Scalar>,
    /// Minimum mask relief around copper in mm.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_solder_mask_annular_ring: Option<Scalar>,
    /// Minimum length of the longer side of an ink island’s bounding box in mm.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_silkscreen_text_height: Option<Scalar>,
    /// Exclusive upper limit in degrees for positive copper openings and trace junctions.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub acid_trap_angle: Option<Scalar>,
    /// Largest allowed ratio between high and low qualifying copper areas.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub max_copper_imbalance_ratio: Option<Scalar>,
    /// Required copper margin around a drill in mm.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub annular_ring: Option<Scalar>,
    /// Drill spacing and keepout distance in mm.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub drill_clearance: Option<Scalar>,
    /// Board thickness in mm for the drill aspect ratio.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub board_thickness: Option<Scalar>,
    /// Maximum ratio of board thickness to drill diameter.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub max_drill_aspect_ratio: Option<Scalar>,
    /// Spacing limit for different nets in mm.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub net_clearance: Option<Scalar>,
    /// Cross-layer registration allowance in mm.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub registration_tolerance: Option<Scalar>,
    /// Clearance from panel graphics and reviewed holes in mm.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub panel_clearance: Option<Scalar>,
    /// Position matching tolerance for IPC-D-356 evidence in mm.
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub ipc356_tolerance: Option<Scalar>,
    /// Area cutoff in mm².
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub min_area: Option<Scalar>,
    /// Layer sanity cap in mm².
    #[serde(default, deserialize_with = "crate::scalar::deserialize_optional")]
    pub max_layer_area: Option<Scalar>,
    /// Age limit in days for generated dates.
    pub generated_date_stale_days: Option<usize>,
    /// Base assembly process. Defaults to production SMT.
    pub assembly_profile: Option<AssemblyProfile>,
    /// Per-setting replacements for the selected assembly process.
    pub assembly: AssemblyPolicyConfig,
    /// Base release package. Defaults to full production.
    pub package_profile: Option<PackageProfile>,
    /// Per-artifact requirements that override the package profile.
    pub required_artifacts: ArtifactRequirementsConfig,
    /// Per-layer requirements that override the package profile.
    pub required_layers: LayerRequirementsConfig,
    /// Exact KiCad copper names for the file runner. Empty selects all layers.
    /// CLI names replace this list. Checks using these names report uncertainty
    /// if any supplied board lacks a parsed feature on a requested layer.
    pub kicad_copper_layers: Vec<String>,
    /// Optional material and layer declarations for stackup and impedance review.
    pub stackup: Option<StackupConfig>,
    /// Ordered net constraints. The consumer resolves selection and inheritance.
    pub net_classes: Vec<NetClassConfig>,
}

#[derive(Clone, Debug)]
/// Selected thresholds and manufacturing policies for one run.
///
/// [`effective_rules`] retains exact scalar inputs and parses built-in decimal
/// defaults exactly. Resolving a threshold does not validate it against the
/// board or establish that a geometry decision will succeed.
pub struct EffectiveRules {
    /// Signed offset applied to each mask island for overlap review, in mm (0.15).
    pub keepout: Scalar,
    /// General edge and layer clearance in mm (0.25). Also scales assembly defaults.
    pub clearance: Scalar,
    /// Signed copper offset in mm for paste overhang (0). Positive values expand copper.
    pub paste_tolerance: Scalar,
    /// Lower inclusive ratio of selected paste aperture union area to copper area (0.50).
    pub min_paste_area_ratio: Scalar,
    /// Upper inclusive paste-to-copper area ratio (1.20). Includes aperture overhang.
    pub max_paste_area_ratio: Scalar,
    /// Lower inclusive ratio of selected mask opening union area to copper area (1).
    pub min_solder_mask_opening_area_ratio: Scalar,
    /// Upper inclusive mask-to-copper area ratio (3). Includes openings beyond the pad.
    pub max_solder_mask_opening_area_ratio: Scalar,
    /// Stencil thickness in mm (0.12). Nonpositive values disable the wall-area ratio check.
    pub stencil_thickness: Scalar,
    /// Minimum ratio of aperture area to estimated stencil wall area (0.66).
    /// Estimate the wall area as bounding-box perimeter times stencil thickness.
    pub min_stencil_area_ratio: Scalar,
    /// Minimum feature width in mm (0.15) for copper, legend and other width checks.
    pub min_width: Scalar,
    /// Mask sliver, opening width and opening spacing threshold in mm (0.1).
    pub min_mask_width: Scalar,
    /// Minimum mask relief around copper in mm (0.05).
    pub min_solder_mask_annular_ring: Scalar,
    /// Minimum length of the longer side of an ink island’s bounding box in mm (0.80).
    /// Nonpositive values disable this review.
    pub min_silkscreen_text_height: Scalar,
    /// Exclusive upper limit in degrees for positive copper openings and trace junctions (30).
    pub acid_trap_angle: Scalar,
    /// Largest allowed ratio between high and low qualifying copper areas (3).
    pub max_copper_imbalance_ratio: Scalar,
    /// Required copper margin around a drill in mm (0.15).
    pub annular_ring: Scalar,
    /// Drill spacing and keepout distance in mm (0.25).
    pub drill_clearance: Scalar,
    /// Board thickness in mm for the drill aspect ratio (1.6).
    pub board_thickness: Scalar,
    /// Maximum ratio of board thickness to drill diameter (10).
    pub max_drill_aspect_ratio: Scalar,
    /// Spacing limit for different nets in mm (0.15). Also scales assembly defaults.
    pub net_clearance: Scalar,
    /// Cross-layer registration allowance in mm (0.1).
    pub registration_tolerance: Scalar,
    /// Clearance from panel graphics and reviewed holes in mm (0.5).
    pub panel_clearance: Scalar,
    /// Position matching tolerance for IPC-D-356 evidence in mm (0.1).
    pub ipc356_tolerance: Scalar,
    /// Area cutoff in mm² (1e-9). Each rule specifies whether it filters profiles or results.
    pub min_area: Scalar,
    /// Optional layer sanity cap in mm². Absent by default.
    pub max_layer_area: Option<Scalar>,
    /// Age limit in days for generated dates (90). Manifest review falls back to 90 for zero or
    /// values above `i64::MAX`.
    pub generated_date_stale_days: usize,
    /// Assembly thresholds after profile selection and individual replacements.
    pub assembly: AssemblyRules,
    /// Profile used to derive the initial artifact and layer requirements.
    pub package_profile: PackageProfile,
    /// Sidecar documents and files required for manifest review.
    pub required_artifacts: ArtifactRequirements,
    /// Layer and drill data required for manifest review.
    pub required_layers: LayerRequirements,
}

impl RuleConfig {
    /// Read a UTF-8 JSON object, preserving numeric rule tokens for exact parsing.
    /// Missing fields use the configuration defaults. Unknown fields are ignored.
    /// I/O and deserialization errors include the path. This reads the whole file.
    pub fn load(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path)
            .with_context(|| format!("failed to read {}", path.display()))?;
        serde_json::from_str(&text)
            .with_context(|| format!("failed to parse config {}", path.display()))
    }
}

#[derive(Default)]
/// Optional replacements for the deck thresholds. Each `Some` wins over
/// the corresponding [`RuleConfig`] value, including a supplied zero. Use
/// [`Default::default`] to keep the entire deck. A missing override cannot
/// remove a configured layer area cap or change a manufacturing profile.
pub struct RuleOverrides {
    /// Replace the signed offset applied to each mask island for overlap review, in mm.
    pub keepout: Option<Scalar>,
    /// Replace the general edge and layer clearance in mm.
    pub clearance: Option<Scalar>,
    /// Replace the signed copper offset in mm for paste overhang.
    pub paste_tolerance: Option<Scalar>,
    /// Replace the lower inclusive ratio of selected paste aperture union area to copper area.
    pub min_paste_area_ratio: Option<Scalar>,
    /// Replace the upper inclusive paste-to-copper area ratio.
    pub max_paste_area_ratio: Option<Scalar>,
    /// Replace the lower inclusive ratio of selected mask opening union area to copper area.
    pub min_solder_mask_opening_area_ratio: Option<Scalar>,
    /// Replace the upper inclusive mask-to-copper area ratio.
    pub max_solder_mask_opening_area_ratio: Option<Scalar>,
    /// Replace the stencil thickness in mm.
    pub stencil_thickness: Option<Scalar>,
    /// Replace the minimum ratio of aperture area to estimated stencil wall area.
    pub min_stencil_area_ratio: Option<Scalar>,
    /// Replace the minimum feature width in mm.
    pub min_width: Option<Scalar>,
    /// Replace the mask sliver, opening width and opening spacing threshold in mm.
    pub min_mask_width: Option<Scalar>,
    /// Replace the minimum mask relief around copper in mm.
    pub min_solder_mask_annular_ring: Option<Scalar>,
    /// Replace the minimum length of the longer side of an ink island’s bounding box in mm.
    pub min_silkscreen_text_height: Option<Scalar>,
    /// Replace the exclusive upper limit in degrees for positive copper openings and trace junctions.
    pub acid_trap_angle: Option<Scalar>,
    /// Replace the largest allowed ratio between high and low qualifying copper areas.
    pub max_copper_imbalance_ratio: Option<Scalar>,
    /// Replace the required copper margin around a drill in mm.
    pub annular_ring: Option<Scalar>,
    /// Replace the drill spacing and keepout distance in mm.
    pub drill_clearance: Option<Scalar>,
    /// Replace the board thickness in mm for the drill aspect ratio.
    pub board_thickness: Option<Scalar>,
    /// Replace the maximum ratio of board thickness to drill diameter.
    pub max_drill_aspect_ratio: Option<Scalar>,
    /// Replace the spacing limit for different nets in mm.
    pub net_clearance: Option<Scalar>,
    /// Replace the cross-layer registration allowance in mm.
    pub registration_tolerance: Option<Scalar>,
    /// Replace the clearance from panel graphics and reviewed holes in mm.
    pub panel_clearance: Option<Scalar>,
    /// Replace the position matching tolerance for IPC-D-356 evidence in mm.
    pub ipc356_tolerance: Option<Scalar>,
    /// Replace the area cutoff in mm².
    pub min_area: Option<Scalar>,
    /// Replace the layer sanity cap in mm².
    pub max_layer_area: Option<Scalar>,
    /// Replace the age limit in days for generated dates.
    pub generated_date_stale_days: Option<usize>,
}

/// Select each override, then the corresponding deck value, then the
/// built-in default documented on [`EffectiveRules`]. An absent area cap
/// stays absent. No range validation or threshold reordering occurs.
///
/// Resolve assembly defaults using the selected clearance, minimum width
/// and net clearance before applying explicit assembly settings. Package
/// requirements start from the chosen profile and honor individual flags,
/// including explicit exclusions. Layer selection, stackup and net classes
/// remain available on `config`.
pub fn effective_rules(config: &RuleConfig, overrides: RuleOverrides) -> EffectiveRules {
    let package_profile = config.package_profile.unwrap_or_default();
    let clearance = pick!(overrides.clearance, config.clearance, 0.25);
    let min_width = pick!(overrides.min_width, config.min_width, 0.15);
    let net_clearance = pick!(overrides.net_clearance, config.net_clearance, 0.15);
    let assembly_profile = config.assembly_profile.unwrap_or_default();
    EffectiveRules {
        keepout: pick!(overrides.keepout, config.keepout, 0.15),
        clearance: clearance.clone(),
        paste_tolerance: pick!(overrides.paste_tolerance, config.paste_tolerance, 0.0),
        min_paste_area_ratio: pick!(
            overrides.min_paste_area_ratio,
            config.min_paste_area_ratio,
            0.50,
        ),
        max_paste_area_ratio: pick!(
            overrides.max_paste_area_ratio,
            config.max_paste_area_ratio,
            1.20,
        ),
        min_solder_mask_opening_area_ratio: pick!(
            overrides.min_solder_mask_opening_area_ratio,
            config.min_solder_mask_opening_area_ratio,
            1.00,
        ),
        max_solder_mask_opening_area_ratio: pick!(
            overrides.max_solder_mask_opening_area_ratio,
            config.max_solder_mask_opening_area_ratio,
            3.00,
        ),
        stencil_thickness: pick!(overrides.stencil_thickness, config.stencil_thickness, 0.12),
        min_stencil_area_ratio: pick!(
            overrides.min_stencil_area_ratio,
            config.min_stencil_area_ratio,
            0.66,
        ),
        min_width: min_width.clone(),
        min_mask_width: pick!(overrides.min_mask_width, config.min_mask_width, 0.1),
        min_solder_mask_annular_ring: pick!(
            overrides.min_solder_mask_annular_ring,
            config.min_solder_mask_annular_ring,
            0.05,
        ),
        min_silkscreen_text_height: pick!(
            overrides.min_silkscreen_text_height,
            config.min_silkscreen_text_height,
            0.80,
        ),
        acid_trap_angle: pick!(overrides.acid_trap_angle, config.acid_trap_angle, 30.0),
        max_copper_imbalance_ratio: pick!(
            overrides.max_copper_imbalance_ratio,
            config.max_copper_imbalance_ratio,
            3.0,
        ),
        annular_ring: pick!(overrides.annular_ring, config.annular_ring, 0.15),
        drill_clearance: pick!(overrides.drill_clearance, config.drill_clearance, 0.25),
        board_thickness: pick!(overrides.board_thickness, config.board_thickness, 1.6),
        max_drill_aspect_ratio: pick!(
            overrides.max_drill_aspect_ratio,
            config.max_drill_aspect_ratio,
            10.0,
        ),
        net_clearance: net_clearance.clone(),
        registration_tolerance: pick!(
            overrides.registration_tolerance,
            config.registration_tolerance,
            0.1,
        ),
        panel_clearance: pick!(overrides.panel_clearance, config.panel_clearance, 0.5),
        ipc356_tolerance: pick!(overrides.ipc356_tolerance, config.ipc356_tolerance, 0.1),
        min_area: pick!(overrides.min_area, config.min_area, 1.0e-9),
        max_layer_area: overrides
            .max_layer_area
            .or_else(|| config.max_layer_area.clone()),
        generated_date_stale_days: overrides
            .generated_date_stale_days
            .or(config.generated_date_stale_days)
            .unwrap_or(90),
        assembly: AssemblyRules::resolve(
            assembly_profile,
            &config.assembly,
            AssemblyBaseRules {
                clearance,
                min_width,
                net_clearance,
            },
        ),
        package_profile,
        required_artifacts: ArtifactRequirements::resolve(
            package_profile,
            &config.required_artifacts,
        ),
        required_layers: LayerRequirements::resolve(package_profile, &config.required_layers),
    }
}

#[cfg(test)]
/// Verify exact scalar selection, configuration errors and profile precedence.
mod tests {
    use std::fs;

    use crate::assembly_policy::AssemblyProfile;
    use crate::package_policy::PackageProfile;

    use super::{RuleConfig, RuleOverrides, effective_rules};

    /// Exercise all three selection levels and the default assembly and package policies.
    #[test]
    fn cli_overrides_config_and_defaults() {
        let config = RuleConfig {
            keepout: Some(crate::scalar::scalar("0.2")),
            min_area: Some(crate::scalar::scalar("0.01")),
            ..RuleConfig::default()
        };
        let rules = effective_rules(
            &config,
            RuleOverrides {
                keepout: Some(crate::scalar::scalar("0.3")),
                clearance: None,
                paste_tolerance: None,
                min_paste_area_ratio: None,
                max_paste_area_ratio: None,
                min_solder_mask_opening_area_ratio: None,
                max_solder_mask_opening_area_ratio: None,
                stencil_thickness: None,
                min_stencil_area_ratio: None,
                min_width: None,
                min_mask_width: None,
                min_solder_mask_annular_ring: None,
                min_silkscreen_text_height: None,
                acid_trap_angle: None,
                max_copper_imbalance_ratio: None,
                annular_ring: None,
                drill_clearance: None,
                board_thickness: None,
                max_drill_aspect_ratio: None,
                net_clearance: None,
                registration_tolerance: None,
                panel_clearance: None,
                ipc356_tolerance: None,
                min_area: None,
                max_layer_area: None,
                generated_date_stale_days: Some(30),
            },
        );

        assert_eq!(rules.keepout, crate::scalar::scalar("0.3"));
        assert_eq!(rules.min_area, crate::scalar::scalar("0.01"));
        assert_eq!(rules.clearance, crate::scalar::scalar("0.25"));
        assert_eq!(
            rules.min_solder_mask_opening_area_ratio,
            crate::scalar::scalar("1.0")
        );
        assert_eq!(
            rules.max_solder_mask_opening_area_ratio,
            crate::scalar::scalar("3.0")
        );
        assert_eq!(
            rules.min_solder_mask_annular_ring,
            crate::scalar::scalar("0.05")
        );
        assert_eq!(
            rules.min_silkscreen_text_height,
            crate::scalar::scalar("0.80")
        );
        assert_eq!(rules.generated_date_stale_days, 30);
        assert_eq!(rules.assembly.profile, AssemblyProfile::ProductionSmt);
        assert_eq!(rules.assembly.component_edge_clearance, 0.5);
        assert_eq!(rules.package_profile, PackageProfile::FullProduction);
        assert!(rules.required_artifacts.bom);
        assert!(rules.required_layers.top_mask);
    }

    /// The configured limit exceeds a right angle by less than one
    /// binary64 step. The exact value must reach the check unchanged.
    #[test]
    fn copper_angle_preserves_decimal_and_override() {
        let deck: RuleConfig =
            serde_json::from_str(r#"{"acid_trap_angle":90.00000000000000001}"#).unwrap();
        let copper = crate::geometry::polygon_to_profile(
            crate::geometry::rect_polygon([0., 0.], [2., 2.], 0.),
            None,
        );
        let review = |overrides| {
            let rules = effective_rules(&deck, overrides);
            crate::checks::acid_trap_candidates("F.Cu", &copper, &rules.acid_trap_angle)
        };
        let rows = review(RuleOverrides::default());
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].check, "acid-trap-candidate");
        assert_eq!(
            rows[0].locations,
            [[-1., -1.], [1., -1.], [1., 1.], [-1., 1.]]
        );
        assert!(
            review(RuleOverrides {
                acid_trap_angle: Some(90.into()),
                ..Default::default()
            })
            .is_empty()
        );
        assert_eq!(
            effective_rules(&RuleConfig::default(), RuleOverrides::default()).acid_trap_angle,
            crate::Scalar::from(30)
        );
    }

    /// Propagate malformed JSON from a file through the public loader.
    #[test]
    fn rejects_malformed_config_json() {
        let path =
            std::env::temp_dir().join(format!("hyperdrc-bad-config-{}.json", std::process::id()));
        fs::write(&path, "{not-json").unwrap();

        let result = RuleConfig::load(&path);

        assert!(result.is_err());
        let _ = fs::remove_file(path);
    }

    /// Ignore an unknown key while preserving explicit exclusions and a copper layer filter.
    #[test]
    fn loads_config_with_unknown_fields_ignored() {
        let path =
            std::env::temp_dir().join(format!("hyperdrc-config-{}.json", std::process::id()));
        fs::write(
            &path,
            r#"{
              "keepout":0.42,
              "generated_date_stale_days":45,
              "package_profile": "fabrication-only",
              "required_artifacts": {
                "bom": true,
                "centroid": false,
                "netlist": false,
                "rout_drawing": false
              },
              "required_layers": {
                "board_outline": true,
                "drill_data": true,
                "top_paste": false,
                "bottom_paste": false,
                "top_silkscreen": false,
                "bottom_silkscreen": false
              },
              "kicad_copper_layers":["F.Cu"],
              "unknown":true
            }"#,
        )
        .unwrap();

        let config = RuleConfig::load(&path).unwrap();

        assert_eq!(config.keepout, Some(crate::scalar::scalar("0.42")));
        assert_eq!(config.generated_date_stale_days, Some(45));
        assert_eq!(
            config.package_profile,
            Some(PackageProfile::FabricationOnly)
        );
        assert_eq!(config.required_artifacts.bom, Some(true));
        assert_eq!(config.required_artifacts.centroid, Some(false));
        assert_eq!(config.required_artifacts.netlist, Some(false));
        assert_eq!(config.required_artifacts.rout_drawing, Some(false));
        assert_eq!(config.required_layers.board_outline, Some(true));
        assert_eq!(config.required_layers.drill_data, Some(true));
        assert_eq!(config.required_layers.top_paste, Some(false));
        assert_eq!(config.required_layers.bottom_paste, Some(false));
        assert_eq!(config.required_layers.top_silkscreen, Some(false));
        assert_eq!(config.required_layers.bottom_silkscreen, Some(false));
        assert_eq!(config.kicad_copper_layers, vec!["F.Cu"]);
        let _ = fs::remove_file(path);
    }

    /// Select fabrication documents and drill data without requiring assembly inputs.
    #[test]
    fn package_profile_sets_manifest_policy_defaults() {
        let config = RuleConfig {
            package_profile: Some(PackageProfile::FabricationOnly),
            ..RuleConfig::default()
        };
        let rules = effective_rules(
            &config,
            RuleOverrides {
                keepout: None,
                clearance: None,
                paste_tolerance: None,
                min_paste_area_ratio: None,
                max_paste_area_ratio: None,
                min_solder_mask_opening_area_ratio: None,
                max_solder_mask_opening_area_ratio: None,
                stencil_thickness: None,
                min_stencil_area_ratio: None,
                min_width: None,
                min_mask_width: None,
                min_solder_mask_annular_ring: None,
                min_silkscreen_text_height: None,
                acid_trap_angle: None,
                max_copper_imbalance_ratio: None,
                annular_ring: None,
                drill_clearance: None,
                board_thickness: None,
                max_drill_aspect_ratio: None,
                net_clearance: None,
                registration_tolerance: None,
                panel_clearance: None,
                ipc356_tolerance: None,
                min_area: None,
                max_layer_area: None,
                generated_date_stale_days: None,
            },
        );

        assert_eq!(rules.package_profile, PackageProfile::FabricationOnly);
        assert!(rules.required_artifacts.fab_drawing);
        assert!(!rules.required_artifacts.centroid);
        assert!(rules.required_layers.board_outline);
        assert!(!rules.required_layers.top_paste);
    }

    /// Override individual assembly package requirements in both directions.
    #[test]
    fn explicit_manifest_policy_fields_override_profile_defaults() {
        let config = RuleConfig {
            package_profile: Some(PackageProfile::AssemblyOnly),
            required_artifacts: crate::package_policy::ArtifactRequirementsConfig {
                netlist: Some(true),
                assembly_drawing: Some(false),
                ..Default::default()
            },
            required_layers: crate::package_policy::LayerRequirementsConfig {
                drill_data: Some(true),
                top_paste: Some(false),
                ..Default::default()
            },
            ..RuleConfig::default()
        };
        let rules = effective_rules(
            &config,
            RuleOverrides {
                keepout: None,
                clearance: None,
                paste_tolerance: None,
                min_paste_area_ratio: None,
                max_paste_area_ratio: None,
                min_solder_mask_opening_area_ratio: None,
                max_solder_mask_opening_area_ratio: None,
                stencil_thickness: None,
                min_stencil_area_ratio: None,
                min_width: None,
                min_mask_width: None,
                min_solder_mask_annular_ring: None,
                min_silkscreen_text_height: None,
                acid_trap_angle: None,
                max_copper_imbalance_ratio: None,
                annular_ring: None,
                drill_clearance: None,
                board_thickness: None,
                max_drill_aspect_ratio: None,
                net_clearance: None,
                registration_tolerance: None,
                panel_clearance: None,
                ipc356_tolerance: None,
                min_area: None,
                max_layer_area: None,
                generated_date_stale_days: None,
            },
        );

        assert_eq!(rules.package_profile, PackageProfile::AssemblyOnly);
        assert!(rules.required_artifacts.bom);
        assert!(rules.required_artifacts.netlist);
        assert!(!rules.required_artifacts.assembly_drawing);
        assert!(rules.required_layers.drill_data);
        assert!(!rules.required_layers.top_paste);
        assert!(rules.required_layers.bottom_paste);
    }

    /// Parse the five additional process names and check their connector clearance defaults.
    #[test]
    fn extended_assembly_profiles_parse_and_resolve_defaults() {
        for (name, profile, expected_connector_clearance) in [
            ("hand-assembly", AssemblyProfile::HandAssembly, 1.0),
            ("selective-solder", AssemblyProfile::SelectiveSolder, 0.75),
            ("wave-solder", AssemblyProfile::WaveSolder, 0.75),
            ("press-fit", AssemblyProfile::PressFit, 1.25),
            ("conformal-coating", AssemblyProfile::ConformalCoating, 1.0),
        ] {
            let json = format!(r#"{{"assembly_profile":"{name}"}}"#);
            let parsed: RuleConfig = serde_json::from_str(&json).unwrap();
            assert_eq!(parsed.assembly_profile, Some(profile));
            let config = RuleConfig {
                assembly_profile: Some(profile),
                ..RuleConfig::default()
            };
            let rules = effective_rules(&config, RuleOverrides::default());

            assert_eq!(rules.assembly.profile, profile);
            assert_eq!(
                rules.assembly.connector_rework_clearance,
                expected_connector_clearance
            );
        }
    }

    /// Retain stackup limits, assembly overrides, region selection and differential constraints.
    #[test]
    fn loads_stackup_and_net_class_sections() {
        let path = std::env::temp_dir().join(format!(
            "hyperdrc-constraints-config-{}.json",
            std::process::id()
        ));
        fs::write(
            &path,
            r#"{
              "stackup": {
                "copper_layer_count": 2,
                "finished_thickness": 1.6,
                "impedance_controlled": true,
                "material_family": "FR-4",
                "material_dielectric_constant": 4.2,
                "material_loss_tangent": 0.018,
                "material_tg_c": 150.0,
                "surface_finish": "enig",
                "soldermask_process": "LPI",
                "soldermask_color": "green",
                "target_ipc_class": "IPC Class 2",
                "fabricator_profile": "prototype-fab",
                "fabrication_capability": {
                  "max_copper_layers": 4,
                  "preferred_max_copper_layers": 2,
                  "cost_escalation_copper_layers": 3,
                  "min_finished_thickness": 0.6,
                  "preferred_min_finished_thickness": 0.8,
                  "preferred_max_finished_thickness": 1.6,
                  "max_finished_thickness": 2.4,
                  "preferred_min_copper_weight_oz": 0.5,
                  "preferred_max_copper_weight_oz": 2.0,
                  "cost_escalation_copper_weight_oz": 3.0,
                  "preferred_min_dielectric_thickness": 0.075,
                  "cost_escalation_min_dielectric_thickness": 0.05,
                  "max_loss_tangent": 0.025,
                  "min_tg_c": 130.0
                },
                "layers": [
                  {"name":"F.Cu","kind":"copper","copper_weight_oz":1.0},
                  {"name":"dielectric","kind":"dielectric","dielectric_thickness":1.5},
                  {"name":"B.Cu","kind":"copper","copper_weight_oz":1.0}
                ]
              },
              "assembly_profile": "test-fixture",
              "assembly": {
                "component_edge_clearance": 0.6,
                "testpoint_min_diameter": 0.45,
                "tooling_min_diameter": 1.2,
                "dense_pad_pitch": 0.65,
                "selective_solder_keepout": 0.8,
                "press_fit_keepout": 1.1,
                "conformal_coating_keepout": 0.9
              },
              "net_classes": [
                {
                  "name": "power",
                  "nets": ["VBUS"],
                  "net_patterns": ["PWR_*"],
                  "regions": [
                    {
                      "name": "power-entry",
                      "min_x": 0.0,
                      "min_y": 0.0,
                      "max_x": 25.0,
                      "max_y": 15.0,
                      "layers": ["F.Cu", "B.Cu"]
                    }
                  ],
                  "min_width": 0.5,
                  "min_clearance": 0.25,
                  "max_layer_count": 1,
                  "min_via_count": 2,
                  "min_current_width": 0.75,
                  "min_voltage_clearance": 0.5,
                  "requires_reference_plane": true,
                  "requires_impedance_control": true,
                  "target_impedance_ohms": 50.0,
                  "impedance_tolerance_ohms": 5.0,
                  "max_via_count": 4,
                  "max_length": 75.0
                },
                {
                  "name": "usb-p",
                  "extends": ["power"],
                  "nets": ["USB_D+"],
                  "differential_pair": "usb",
                  "differential_role": "positive",
                  "target_impedance_ohms": 90.0,
                  "impedance_tolerance_ohms": 10.0,
                  "min_pair_spacing": 0.12,
                  "max_pair_spacing": 0.22,
                  "max_pair_skew": 0.15
                }
              ]
            }"#,
        )
        .unwrap();

        let config = RuleConfig::load(&path).unwrap();

        assert_eq!(config.assembly_profile, Some(AssemblyProfile::TestFixture));
        assert_eq!(
            config.assembly.component_edge_clearance,
            Some(crate::scalar::scalar("0.6"))
        );
        assert_eq!(
            config.assembly.testpoint_min_diameter,
            Some(crate::scalar::scalar("0.45"))
        );
        assert_eq!(
            config.assembly.tooling_min_diameter,
            Some(crate::scalar::scalar("1.2"))
        );
        assert_eq!(
            config.assembly.dense_pad_pitch,
            Some(crate::scalar::scalar("0.65"))
        );
        assert_eq!(
            config.assembly.selective_solder_keepout,
            Some(crate::scalar::scalar("0.8"))
        );
        assert_eq!(
            config.assembly.press_fit_keepout,
            Some(crate::scalar::scalar("1.1"))
        );
        assert_eq!(
            config.assembly.conformal_coating_keepout,
            Some(crate::scalar::scalar("0.9"))
        );
        let stackup = config.stackup.unwrap();
        assert_eq!(stackup.copper_layer_count, Some(2));
        assert_eq!(stackup.material_family.as_deref(), Some("FR-4"));
        assert_eq!(
            stackup.material_dielectric_constant,
            Some(crate::scalar::scalar("4.2"))
        );
        assert_eq!(
            stackup.material_loss_tangent,
            Some(crate::scalar::scalar("0.018"))
        );
        assert_eq!(stackup.material_tg_c, Some(crate::scalar::scalar("150.0")));
        assert_eq!(stackup.soldermask_process.as_deref(), Some("LPI"));
        assert_eq!(stackup.target_ipc_class.as_deref(), Some("IPC Class 2"));
        assert_eq!(stackup.fabrication_capability.max_copper_layers, Some(4));
        assert_eq!(
            stackup.fabrication_capability.preferred_max_copper_layers,
            Some(2)
        );
        assert_eq!(
            stackup.fabrication_capability.cost_escalation_copper_layers,
            Some(3)
        );
        assert_eq!(
            stackup.fabrication_capability.min_finished_thickness,
            Some(crate::scalar::scalar("0.6"))
        );
        assert_eq!(
            stackup
                .fabrication_capability
                .preferred_min_finished_thickness,
            Some(crate::scalar::scalar("0.8"))
        );
        assert_eq!(
            stackup
                .fabrication_capability
                .preferred_max_finished_thickness,
            Some(crate::scalar::scalar("1.6"))
        );
        assert_eq!(
            stackup
                .fabrication_capability
                .preferred_min_copper_weight_oz,
            Some(crate::scalar::scalar("0.5"))
        );
        assert_eq!(
            stackup
                .fabrication_capability
                .preferred_max_copper_weight_oz,
            Some(crate::scalar::scalar("2.0"))
        );
        assert_eq!(
            stackup
                .fabrication_capability
                .cost_escalation_copper_weight_oz,
            Some(crate::scalar::scalar("3.0"))
        );
        assert_eq!(
            stackup
                .fabrication_capability
                .preferred_min_dielectric_thickness,
            Some(crate::scalar::scalar("0.075"))
        );
        assert_eq!(
            stackup
                .fabrication_capability
                .cost_escalation_min_dielectric_thickness,
            Some(crate::scalar::scalar("0.05"))
        );
        assert_eq!(
            stackup.fabrication_capability.max_loss_tangent,
            Some(crate::scalar::scalar("0.025"))
        );
        assert_eq!(
            stackup.fabrication_capability.min_tg_c,
            Some(crate::scalar::scalar("130.0"))
        );
        assert_eq!(config.net_classes[0].name, "power");
        assert_eq!(config.net_classes[0].net_patterns, vec!["PWR_*"]);
        assert_eq!(config.net_classes[0].regions[0].name, "power-entry");
        assert_eq!(
            config.net_classes[0].regions[0].max_x,
            Some(crate::scalar::scalar("25.0"))
        );
        assert_eq!(
            config.net_classes[0].regions[0].layers,
            vec!["F.Cu", "B.Cu"]
        );
        assert_eq!(
            config.net_classes[0].min_current_width,
            Some(crate::scalar::scalar("0.75"))
        );
        assert_eq!(
            config.net_classes[0].min_voltage_clearance,
            Some(crate::scalar::scalar("0.5"))
        );
        assert_eq!(config.net_classes[0].requires_reference_plane, Some(true));
        assert_eq!(config.net_classes[0].requires_impedance_control, Some(true));
        assert_eq!(
            config.net_classes[0].target_impedance_ohms,
            Some(crate::scalar::scalar("50.0"))
        );
        assert_eq!(
            config.net_classes[0].impedance_tolerance_ohms,
            Some(crate::scalar::scalar("5.0"))
        );
        assert_eq!(config.net_classes[0].max_via_count, Some(4));
        assert_eq!(
            config.net_classes[0].max_length,
            Some(crate::scalar::scalar("75.0"))
        );
        assert_eq!(
            config.net_classes[1].differential_pair.as_deref(),
            Some("usb")
        );
        assert_eq!(config.net_classes[1].extends, vec!["power"]);
        assert_eq!(
            config.net_classes[1].min_pair_spacing,
            Some(crate::scalar::scalar("0.12"))
        );
        assert_eq!(
            config.net_classes[1].max_pair_spacing,
            Some(crate::scalar::scalar("0.22"))
        );
        assert_eq!(
            config.net_classes[1].max_pair_skew,
            Some(crate::scalar::scalar("0.15"))
        );
        assert_eq!(
            config.net_classes[1].target_impedance_ohms,
            Some(crate::scalar::scalar("90.0"))
        );
        assert_eq!(
            config.net_classes[1].impedance_tolerance_ohms,
            Some(crate::scalar::scalar("10.0"))
        );
        let _ = fs::remove_file(path);
    }
}
