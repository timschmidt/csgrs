//! Select missing-deliverable warnings for [`crate::checks::file_manifest_readiness`].
//!
//! The rule deck starts from [`PackageProfile`] and applies explicit overrides
//! for each file and layer. Disabling a requirement leaves other checks active,
//! including duplicate sidecars and the error for no recognized copper.
//! A profile describes what to look for. It cannot establish that a file is
//! readable, current or geometrically correct.

use serde::Deserialize;

/// Default sets for a package handoff. Rule decks use kebab-case names,
/// for example `"fabrication-only"`. Every profile requests a README.
#[derive(Copy, Clone, Debug, Default, Deserialize, Eq, PartialEq)]
#[serde(rename_all = "kebab-case")]
pub enum PackageProfile {
    /// Default to every listed sidecar and layer, including the rout drawing.
    #[default]
    FullProduction,
    /// Request the fabrication drawing, outline, drill data and both solder masks.
    FabricationOnly,
    /// Request the BOM, centroid table, assembly drawing, paste and silkscreen on both sides.
    AssemblyOnly,
    /// Request the netlist with no optional layer requirements.
    ElectricalTest,
}

/// Per-sidecar overrides for [`ArtifactRequirements::resolve`]. Missing or null entries
/// inherit the profile. Explicit `false` disables the missing-item warning.
#[derive(Clone, Debug, Deserialize, Default)]
#[serde(default)]
pub struct ArtifactRequirementsConfig {
    /// Override the requirement for the bill of materials.
    pub bom: Option<bool>,
    /// Override the requirement for the component placement table.
    pub centroid: Option<bool>,
    /// Override the requirement for the electrical netlist.
    pub netlist: Option<bool>,
    /// Override the requirement for the fabrication drawing.
    pub fab_drawing: Option<bool>,
    /// Override the requirement for the assembly drawing.
    pub assembly_drawing: Option<bool>,
    /// Override the requirement for the package README or release notes.
    pub readme: Option<bool>,
    /// Override the requirement for the routing drawing.
    pub rout_drawing: Option<bool>,
}

/// Per-layer overrides for [`LayerRequirements::resolve`]. Missing or null entries
/// inherit the profile. Explicit `false` disables the missing-item warning.
#[derive(Clone, Debug, Deserialize, Default)]
#[serde(default)]
pub struct LayerRequirementsConfig {
    /// Override the requirement for an outline layer or separately supplied board outline.
    pub board_outline: Option<bool>,
    /// Override the requirement for Excellon or KiCad drill data.
    pub drill_data: Option<bool>,
    /// Override the requirement for top solder mask openings when top copper is present.
    pub top_mask: Option<bool>,
    /// Override the requirement for bottom solder mask openings when bottom copper is present.
    pub bottom_mask: Option<bool>,
    /// Override the requirement for top paste when top copper is present.
    pub top_paste: Option<bool>,
    /// Override the requirement for bottom paste when bottom copper is present.
    pub bottom_paste: Option<bool>,
    /// Override the requirement for top silkscreen when top copper is present.
    pub top_silkscreen: Option<bool>,
    /// Override the requirement for bottom silkscreen when bottom copper is present.
    pub bottom_silkscreen: Option<bool>,
}

/// Resolved sidecar requirements for the manifest review.
/// A false flag permits absence. Multiple files of the same role still trigger review.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub struct ArtifactRequirements {
    /// Warn when the package lacks the bill of materials.
    pub bom: bool,
    /// Warn when the package lacks the component placement table.
    pub centroid: bool,
    /// Warn when the package lacks the electrical netlist.
    pub netlist: bool,
    /// Warn when the package lacks the fabrication drawing.
    pub fab_drawing: bool,
    /// Warn when the package lacks the assembly drawing.
    pub assembly_drawing: bool,
    /// Warn when the package lacks the package README or release notes.
    pub readme: bool,
    /// Warn when the package lacks the routing drawing.
    pub rout_drawing: bool,
}

impl ArtifactRequirements {
    /// Apply each explicit sidecar override independently to the selected profile.
    pub fn resolve(profile: PackageProfile, config: &ArtifactRequirementsConfig) -> Self {
        let defaults = Self::for_profile(profile);
        Self {
            bom: config.bom.unwrap_or(defaults.bom),
            centroid: config.centroid.unwrap_or(defaults.centroid),
            netlist: config.netlist.unwrap_or(defaults.netlist),
            fab_drawing: config.fab_drawing.unwrap_or(defaults.fab_drawing),
            assembly_drawing: config.assembly_drawing.unwrap_or(defaults.assembly_drawing),
            readme: config.readme.unwrap_or(defaults.readme),
            rout_drawing: config.rout_drawing.unwrap_or(defaults.rout_drawing),
        }
    }

    /// Determine which missing files to flag before any overrides.
    fn for_profile(profile: PackageProfile) -> Self {
        match profile {
            PackageProfile::FullProduction => Self {
                bom: true,
                centroid: true,
                netlist: true,
                fab_drawing: true,
                assembly_drawing: true,
                readme: true,
                rout_drawing: true,
            },
            PackageProfile::FabricationOnly => Self {
                bom: false,
                centroid: false,
                netlist: false,
                fab_drawing: true,
                assembly_drawing: false,
                readme: true,
                rout_drawing: false,
            },
            PackageProfile::AssemblyOnly => Self {
                bom: true,
                centroid: true,
                netlist: false,
                fab_drawing: false,
                assembly_drawing: true,
                readme: true,
                rout_drawing: false,
            },
            PackageProfile::ElectricalTest => Self {
                bom: false,
                centroid: false,
                netlist: true,
                fab_drawing: false,
                assembly_drawing: false,
                readme: true,
                rout_drawing: false,
            },
        }
    }
}

impl Default for ArtifactRequirements {
    /// Use full production requirements without any overrides.
    fn default() -> Self {
        Self::for_profile(PackageProfile::FullProduction)
    }
}

/// Resolved layer requirements for the manifest review.
/// Side-specific checks apply only when the manifest recognizes copper on that side.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub struct LayerRequirements {
    /// Warn when the package lacks an outline layer or separately supplied board outline.
    pub board_outline: bool,
    /// Warn when the package lacks Excellon or KiCad drill data.
    pub drill_data: bool,
    /// Warn when the package lacks top solder mask openings when top copper is present.
    pub top_mask: bool,
    /// Warn when the package lacks bottom solder mask openings when bottom copper is present.
    pub bottom_mask: bool,
    /// Warn when the package lacks top paste when top copper is present.
    pub top_paste: bool,
    /// Warn when the package lacks bottom paste when bottom copper is present.
    pub bottom_paste: bool,
    /// Warn when the package lacks top silkscreen when top copper is present.
    pub top_silkscreen: bool,
    /// Warn when the package lacks bottom silkscreen when bottom copper is present.
    pub bottom_silkscreen: bool,
}

impl LayerRequirements {
    /// Apply each explicit layer override independently to the selected profile.
    pub fn resolve(profile: PackageProfile, config: &LayerRequirementsConfig) -> Self {
        let defaults = Self::for_profile(profile);
        Self {
            board_outline: config.board_outline.unwrap_or(defaults.board_outline),
            drill_data: config.drill_data.unwrap_or(defaults.drill_data),
            top_mask: config.top_mask.unwrap_or(defaults.top_mask),
            bottom_mask: config.bottom_mask.unwrap_or(defaults.bottom_mask),
            top_paste: config.top_paste.unwrap_or(defaults.top_paste),
            bottom_paste: config.bottom_paste.unwrap_or(defaults.bottom_paste),
            top_silkscreen: config.top_silkscreen.unwrap_or(defaults.top_silkscreen),
            bottom_silkscreen: config
                .bottom_silkscreen
                .unwrap_or(defaults.bottom_silkscreen),
        }
    }

    /// Select the outline, drill and side-specific defaults before any overrides.
    fn for_profile(profile: PackageProfile) -> Self {
        match profile {
            PackageProfile::FullProduction => Self {
                board_outline: true,
                drill_data: true,
                top_mask: true,
                bottom_mask: true,
                top_paste: true,
                bottom_paste: true,
                top_silkscreen: true,
                bottom_silkscreen: true,
            },
            PackageProfile::FabricationOnly => Self {
                board_outline: true,
                drill_data: true,
                top_mask: true,
                bottom_mask: true,
                top_paste: false,
                bottom_paste: false,
                top_silkscreen: false,
                bottom_silkscreen: false,
            },
            PackageProfile::AssemblyOnly => Self {
                board_outline: false,
                drill_data: false,
                top_mask: false,
                bottom_mask: false,
                top_paste: true,
                bottom_paste: true,
                top_silkscreen: true,
                bottom_silkscreen: true,
            },
            PackageProfile::ElectricalTest => Self {
                board_outline: false,
                drill_data: false,
                top_mask: false,
                bottom_mask: false,
                top_paste: false,
                bottom_paste: false,
                top_silkscreen: false,
                bottom_silkscreen: false,
            },
        }
    }
}

impl Default for LayerRequirements {
    /// Use full production requirements without any overrides.
    fn default() -> Self {
        Self::for_profile(PackageProfile::FullProduction)
    }
}

/// Verify profile separation and the precedence of explicit rule-deck fields.
#[cfg(test)]
mod tests {
    use super::{
        ArtifactRequirements, ArtifactRequirementsConfig, LayerRequirements,
        LayerRequirementsConfig, PackageProfile,
    };

    /// Check that a fabrication handoff omits assembly documents and artwork.
    #[test]
    fn fabrication_profile_requires_fab_not_assembly_outputs() {
        let artifacts =
            ArtifactRequirements::resolve(PackageProfile::FabricationOnly, &Default::default());
        let layers =
            LayerRequirements::resolve(PackageProfile::FabricationOnly, &Default::default());

        assert!(artifacts.fab_drawing);
        assert!(!artifacts.bom);
        assert!(!artifacts.centroid);
        assert!(!artifacts.assembly_drawing);
        assert!(layers.board_outline);
        assert!(layers.drill_data);
        assert!(!layers.top_paste);
        assert!(!layers.top_silkscreen);
    }

    /// Enable individual files and layers while preserving unrelated defaults.
    #[test]
    fn package_profile_can_be_overridden_field_by_field() {
        let artifacts = ArtifactRequirements::resolve(
            PackageProfile::FabricationOnly,
            &ArtifactRequirementsConfig {
                bom: Some(true),
                ..Default::default()
            },
        );
        let layers = LayerRequirements::resolve(
            PackageProfile::AssemblyOnly,
            &LayerRequirementsConfig {
                drill_data: Some(true),
                ..Default::default()
            },
        );

        assert!(artifacts.bom);
        assert!(artifacts.fab_drawing);
        assert!(layers.drill_data);
        assert!(layers.top_paste);
    }
}
