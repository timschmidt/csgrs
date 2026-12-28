//! Versioned, digestible PCB manufacturing capability profiles.
//!
//! Profiles are release-review contracts, not vendor warranties. Built-ins are
//! deliberately conservative examples that make native HyperCircuit release
//! calls useful without requiring a rule-deck file.

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::fmt::{self, Display};

use hyperlimit::{Escalation, PredicateOutcome, RefinementNeed};
use hypersolve::work_budget::{self, BudgetExceeded};

use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

use crate::Scalar;
use crate::constraint_policy::FabricationCapabilityConfig;
use crate::scalar::scalar;

/// Stable capability-profile schema identity.
pub const CAPABILITY_PROFILE_SCHEMA: &str = "hyperdrc.capability-profile";
/// Current capability-profile schema revision.
pub const CAPABILITY_PROFILE_VERSION: u32 = 1;

/// Provenance classification for a process capability profile.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CapabilityProfileClass {
    /// Conservative HyperDRC example; never a vendor warranty.
    ExampleNotWarranty,
    /// Customer- or organization-maintained contractual profile.
    CustomerSupplied,
    /// Immutable profile obtained from an external service.
    ExternalService,
}

/// Drill, routed-slot, and via construction limits.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct DrillCapability {
    /// Minimum finished mechanical drill diameter in millimeters.
    pub minimum_mechanical_drill: Option<Scalar>,
    /// Minimum laser drill diameter in millimeters.
    pub minimum_laser_drill: Option<Scalar>,
    /// Minimum routed-slot width in millimeters.
    pub minimum_routed_slot: Option<Scalar>,
    /// Minimum annular ring in millimeters.
    pub minimum_annular_ring: Option<Scalar>,
    /// Maximum mechanical-drill depth/diameter ratio.
    pub maximum_mechanical_aspect_ratio: Option<Scalar>,
    /// Maximum laser-drill depth/diameter ratio.
    pub maximum_laser_aspect_ratio: Option<Scalar>,
    /// Supported typed via processes.
    pub supported_via_processes: Vec<String>,
}

/// Etch, mask, paste, legend, and board-edge limits.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ImagingCapability {
    /// Minimum finished trace width in millimeters.
    pub minimum_trace_width: Option<Scalar>,
    /// Minimum different-net spacing in millimeters.
    pub minimum_spacing: Option<Scalar>,
    /// Minimum copper-to-profile clearance in millimeters.
    pub minimum_copper_to_edge: Option<Scalar>,
    /// Minimum solder-mask dam in millimeters.
    pub minimum_mask_dam: Option<Scalar>,
    /// Minimum legend stroke in millimeters.
    pub minimum_legend_width: Option<Scalar>,
    /// Minimum registration tolerance in millimeters.
    pub registration_tolerance: Option<Scalar>,
    /// Whether controlled-impedance review is available.
    pub controlled_impedance: bool,
}

/// Panel, tooling, and assembly-facing process limits.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PanelAssemblyCapability {
    /// Minimum panel rail width in millimeters.
    pub minimum_rail_width: Option<Scalar>,
    /// Minimum routed web width in millimeters.
    pub minimum_web_width: Option<Scalar>,
    /// Minimum tooling-hole diameter in millimeters.
    pub minimum_tooling_hole: Option<Scalar>,
    /// Minimum global fiducial diameter in millimeters.
    pub minimum_fiducial_diameter: Option<Scalar>,
    /// Maximum component height in millimeters.
    pub maximum_component_height: Option<Scalar>,
    /// Minimum stencil aperture area ratio.
    pub minimum_stencil_area_ratio: Option<Scalar>,
}

/// First profile admission failure. Field names identify the original
/// profile entries, including the two operands of a range comparison.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum CapabilityProfileError {
    /// The schema name or revision is unsupported.
    UnsupportedSchema,
    /// An identity, provenance or disclaimer field is empty after trimming.
    Blank(
        /// Missing top-level field name.
        &'static str,
    ),
    /// A field path is blank or lacks a nonempty list of nonblank check IDs.
    Enforcement(
        /// Offending or absent profile path.
        String,
    ),
    /// A strictly positive dimension, count or ratio was zero or negative.
    NonPositive(
        /// Profile field whose value failed the comparison.
        &'static str,
    ),
    /// A nonnegative loss or cost threshold was negative.
    Negative(
        /// Profile field whose value failed the comparison.
        &'static str,
    ),
    /// Two declared bounds contradict each other.
    Reversed {
        /// Bound that must be less than or equal to the upper bound.
        lower: &'static str,
        /// Bound exceeded by the lower bound.
        upper: &'static str,
    },
    /// STRICT could not establish an ordering. This leaves validity open.
    Undecided {
        /// Field being compared.
        field: &'static str,
        /// Other bound, or `"0"` for a sign check.
        against: &'static str,
        /// Additional proof or refinement requested by Hyperlimit.
        needed: RefinementNeed,
        /// Stage where the comparison stopped.
        stage: Escalation,
    },
    /// The enclosing solver scope denied work or observed cancellation.
    WorkDenied(
        /// First denied request in that scope.
        BudgetExceeded,
    ),
}

impl Display for CapabilityProfileError {
    /// Distinguish invalid inputs from missing proof or solver resources.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnsupportedSchema => f.write_str("unsupported capability profile schema"),
            Self::Blank(field) => write!(f, "capability profile {field} must be nonempty"),
            Self::Enforcement(path) => {
                write!(f, "missing or malformed enforcing checks for {path:?}")
            }
            Self::NonPositive(field) => write!(f, "{field} must be positive"),
            Self::Negative(field) => write!(f, "{field} must be nonnegative"),
            Self::Reversed { lower, upper } => write!(f, "{lower} exceeds {upper}"),
            Self::Undecided {
                field,
                against,
                needed,
                stage,
            } => write!(
                f,
                "ordering {field} against {against} needs {needed:?} at {stage:?}"
            ),
            Self::WorkDenied(error) => error.fmt(f),
        }
    }
}

impl std::error::Error for CapabilityProfileError {
    /// Expose the original solver receipt without parsing the diagnostic.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::WorkDenied(error) => Some(error),
            _ => None,
        }
    }
}

/// Refuse publication in an exhausted or cancelled enclosing work scope.
fn check_work() -> Result<(), CapabilityProfileError> {
    match work_budget::exhaustion() {
        Some(error) => Err(CapabilityProfileError::WorkDenied(error)),
        None => Ok(()),
    }
}

/// Compare two named limits without flattening an unresolved STRICT receipt.
fn compare_limits(
    field: &'static str,
    value: &Scalar,
    against: &'static str,
    bound: &Scalar,
) -> Result<Ordering, CapabilityProfileError> {
    check_work()?;
    let decision = hyperlimit::compare_reals(value, bound, crate::PREDICATE_POLICY);
    check_work()?;
    match decision {
        PredicateOutcome::Decided { value, .. } => Ok(value),
        PredicateOutcome::Unknown { needed, stage } => Err(CapabilityProfileError::Undecided {
            field,
            against,
            needed,
            stage,
        }),
    }
}

/// Require positive dimensions and compare consecutive supplied limits,
/// including across omitted preferred bounds. Equal bounds are admissible.
fn ordered_limits(
    limits: &[(&'static str, &Option<Scalar>)],
) -> Result<(), CapabilityProfileError> {
    let mut previous = None;
    for &(name, value) in limits {
        let Some(value) = value else { continue };
        if !compare_limits(name, value, "0", &Scalar::zero())?.is_gt() {
            return Err(CapabilityProfileError::NonPositive(name));
        }
        if let Some((lower, bound)) = previous
            && compare_limits(lower, bound, name, value)?.is_gt()
        {
            return Err(CapabilityProfileError::Reversed { lower, upper: name });
        }
        previous = Some((name, value));
    }
    Ok(())
}

/// One process capability and its declared enforcing checks. Mutating any
/// public field requires renewed validation before relying on the profile.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CapabilityProfile {
    /// Stable schema identity.
    pub schema: String,
    /// Schema revision.
    pub schema_version: u32,
    /// Stable profile identity.
    pub id: String,
    /// Profile-provider revision.
    pub revision: String,
    /// Provenance and warranty classification.
    pub class: CapabilityProfileClass,
    /// Human-readable source or service locator.
    pub source: String,
    /// Required warning carried into review evidence.
    pub notice: String,
    /// Stack-up ranges consumed by stack-up readiness.
    pub stackup: FabricationCapabilityConfig,
    /// Drill and via capabilities.
    pub drilling: DrillCapability,
    /// Imaging and registration capabilities.
    pub imaging: ImagingCapability,
    /// Panel and assembly capabilities.
    pub panel_assembly: PanelAssemblyCapability,
    /// Supported normalized surface-finish names.
    pub surface_finishes: Vec<String>,
    /// Profile field path to one or more stable enforcing check IDs.
    pub enforcement: BTreeMap<String, Vec<String>>,
}

/// Pair each optional limit with its exact dotted field path. Use the same
/// identifier tokens for access and diagnostics so the paths cannot drift.
macro_rules! profile_limits {
    ($profile:ident, $($group:ident.$field:ident),+ $(,)?) => {
        [$( (concat!(stringify!($group), ".", stringify!($field)), &$profile.$group.$field) ),+]
    };
}

impl CapabilityProfile {
    /// Serialize a copy with sorted, deduplicated surface finishes and
    /// check names per path. Via process order and scalar definitions
    /// remain significant. Serialization does not validate the profile.
    pub fn canonical_bytes(&self) -> Result<Vec<u8>, serde_json::Error> {
        let mut canonical = self.clone();
        canonical.surface_finishes.sort();
        canonical.surface_finishes.dedup();
        for checks in canonical.enforcement.values_mut() {
            checks.sort();
            checks.dedup();
        }
        serde_json::to_vec(&canonical)
    }

    /// Hash [canonical bytes](Self::canonical_bytes) as `sha256:` followed by
    /// lowercase hexadecimal. Call [validate](Self::validate) independently
    /// before using the profile. A digest establishes content identity only.
    pub fn digest(&self) -> Result<String, serde_json::Error> {
        let bytes = self.canonical_bytes()?;
        Ok(format!("sha256:{:x}", Sha256::digest(bytes)))
    }

    /// Admit this profile for native readiness under STRICT.
    ///
    /// Require the current schema, nonblank identity and notice, positive
    /// drill, imaging and assembly limits, and nonempty enforcement lists
    /// for those limits. Check names may belong to external registries.
    /// This does not certify that the selected runner implements each name.
    ///
    /// Supplied physical stackup bounds must be positive and ordered,
    /// including preferred ranges. Cost thresholds and maximum loss may
    /// be zero. Glass transition temperatures in Celsius may be signed.
    /// This checks declared overrides before any board-specific defaults.
    ///
    /// An unresolved comparison retains its refinement request. Shared
    /// work denial and cancellation are reported separately. There is no
    /// independent time, memory or expression-size budget here.
    pub fn validate(&self) -> Result<(), CapabilityProfileError> {
        check_work()?;
        if self.schema != CAPABILITY_PROFILE_SCHEMA
            || self.schema_version != CAPABILITY_PROFILE_VERSION
        {
            return Err(CapabilityProfileError::UnsupportedSchema);
        }
        for (name, value) in [
            ("id", &self.id),
            ("revision", &self.revision),
            ("source", &self.source),
            ("notice", &self.notice),
        ] {
            if value.trim().is_empty() {
                return Err(CapabilityProfileError::Blank(name));
            }
        }
        for (name, value) in profile_limits!(
            self,
            drilling.minimum_mechanical_drill,
            drilling.minimum_laser_drill,
            drilling.minimum_routed_slot,
            drilling.minimum_annular_ring,
            drilling.maximum_mechanical_aspect_ratio,
            drilling.maximum_laser_aspect_ratio,
            imaging.minimum_trace_width,
            imaging.minimum_spacing,
            imaging.minimum_copper_to_edge,
            imaging.minimum_mask_dam,
            imaging.minimum_legend_width,
            imaging.registration_tolerance,
            panel_assembly.minimum_rail_width,
            panel_assembly.minimum_web_width,
            panel_assembly.minimum_tooling_hole,
            panel_assembly.minimum_fiducial_diameter,
            panel_assembly.maximum_component_height,
            panel_assembly.minimum_stencil_area_ratio,
        ) {
            let Some(value) = value else { continue };
            if !compare_limits(name, value, "0", &Scalar::zero())?.is_gt() {
                return Err(CapabilityProfileError::NonPositive(name));
            }
            if !self.enforcement.contains_key(name) {
                return Err(CapabilityProfileError::Enforcement(name.into()));
            }
        }
        for (path, checks) in &self.enforcement {
            if path.trim().is_empty()
                || checks.is_empty()
                || checks.iter().any(|id| id.trim().is_empty())
            {
                return Err(CapabilityProfileError::Enforcement(path.clone()));
            }
        }
        self.validate_stackup()?;
        check_work()
    }

    /// Validate the profile's optional stackup overrides in physical order.
    /// Cost triggers are independent of preferred and hard service bounds.
    fn validate_stackup(&self) -> Result<(), CapabilityProfileError> {
        let stack = &self.stackup;
        ordered_limits(&profile_limits!(
            self,
            stackup.min_finished_thickness,
            stackup.preferred_min_finished_thickness,
            stackup.preferred_max_finished_thickness,
            stackup.max_finished_thickness,
        ))?;
        ordered_limits(&profile_limits!(
            self,
            stackup.min_copper_weight_oz,
            stackup.preferred_min_copper_weight_oz,
            stackup.preferred_max_copper_weight_oz,
            stackup.max_copper_weight_oz,
        ))?;
        ordered_limits(&profile_limits!(
            self,
            stackup.min_dielectric_thickness,
            stackup.preferred_min_dielectric_thickness,
        ))?;
        ordered_limits(&profile_limits!(
            self,
            stackup.min_dielectric_constant,
            stackup.max_dielectric_constant,
        ))?;
        for (name, limit) in profile_limits!(
            self,
            stackup.max_loss_tangent,
            stackup.cost_escalation_copper_weight_oz,
            stackup.cost_escalation_min_dielectric_thickness,
        ) {
            if let Some(value) = limit
                && compare_limits(name, value, "0", &Scalar::zero())?.is_lt()
            {
                return Err(CapabilityProfileError::Negative(name));
            }
        }
        if stack.max_copper_layers == Some(0) {
            return Err(CapabilityProfileError::NonPositive(
                "stackup.max_copper_layers",
            ));
        }
        if stack.preferred_max_copper_layers == Some(0) {
            return Err(CapabilityProfileError::NonPositive(
                "stackup.preferred_max_copper_layers",
            ));
        }
        if let (Some(preferred), Some(max)) =
            (stack.preferred_max_copper_layers, stack.max_copper_layers)
            && preferred > max
        {
            return Err(CapabilityProfileError::Reversed {
                lower: "stackup.preferred_max_copper_layers",
                upper: "stackup.max_copper_layers",
            });
        }
        Ok(())
    }
}

/// Conservative built-in profile optimized for successful first use.
pub fn opinionated_prototype_profile() -> CapabilityProfile {
    example_profile(
        "generic-prototype",
        "2",
        scalar("0.15"),
        scalar("0.15"),
        scalar("0.30"),
        scalar("0.15"),
        4,
    )
}

/// Mainstream multilayer example profile.
pub fn mainstream_profile() -> CapabilityProfile {
    example_profile(
        "generic-mainstream",
        "2",
        scalar("0.10"),
        scalar("0.10"),
        scalar("0.20"),
        scalar("0.10"),
        8,
    )
}

/// Advanced/HDI example profile.
pub fn hdi_profile() -> CapabilityProfile {
    example_profile(
        "generic-hdi",
        "2",
        scalar("0.075"),
        scalar("0.075"),
        scalar("0.15"),
        scalar("0.075"),
        16,
    )
}

/// Construct a built-in example with the supplied trace, spacing, drill,
/// annular ring and layer limits. All three examples share the remaining
/// fields and identify themselves as illustrative. Derive enforcement
/// names from the same check variants used to construct the default plan.
fn example_profile(
    id: &str,
    revision: &str,
    trace: Scalar,
    spacing: Scalar,
    drill: Scalar,
    annular: Scalar,
    layers: usize,
) -> CapabilityProfile {
    use crate::Check;

    let enforcement = [
        (
            "drilling.minimum_mechanical_drill",
            Check::DrillTableConsistency,
        ),
        ("drilling.minimum_laser_drill", Check::ViaInPadReadiness),
        (
            "drilling.minimum_routed_slot",
            Check::AuthoredRoutedSlotReadiness,
        ),
        ("drilling.minimum_annular_ring", Check::AnnularRing),
        (
            "drilling.maximum_mechanical_aspect_ratio",
            Check::DrillAspectRatio,
        ),
        (
            "drilling.maximum_laser_aspect_ratio",
            Check::DrillAspectRatio,
        ),
        ("imaging.minimum_trace_width", Check::CopperWidthReadiness),
        ("imaging.minimum_spacing", Check::DifferentNetSpacing),
        ("imaging.minimum_copper_to_edge", Check::BoardEdgeClearance),
        ("imaging.minimum_mask_dam", Check::SolderMaskSliver),
        ("imaging.minimum_legend_width", Check::SilkscreenMinWidth),
        (
            "imaging.registration_tolerance",
            Check::LayerRegistrationTolerance,
        ),
        (
            "panel_assembly.minimum_rail_width",
            Check::PanelizationClearance,
        ),
        (
            "panel_assembly.minimum_web_width",
            Check::PanelizationClearance,
        ),
        (
            "panel_assembly.minimum_tooling_hole",
            Check::ToolingHoleReadiness,
        ),
        (
            "panel_assembly.minimum_fiducial_diameter",
            Check::FiducialReadiness,
        ),
        (
            "panel_assembly.maximum_component_height",
            Check::ProductionArtifactReadiness,
        ),
        (
            "panel_assembly.minimum_stencil_area_ratio",
            Check::StencilAreaRatioReadiness,
        ),
    ]
    .into_iter()
    .map(|(field, check)| (field.to_owned(), vec![check.slug()]))
    .collect();
    CapabilityProfile {
        schema: CAPABILITY_PROFILE_SCHEMA.into(),
        schema_version: CAPABILITY_PROFILE_VERSION,
        id: id.into(),
        revision: revision.into(),
        class: CapabilityProfileClass::ExampleNotWarranty,
        source: "HyperDRC built-in example".into(),
        notice: "Example capability for early review only; confirm current limits with the selected manufacturer.".into(),
        stackup: FabricationCapabilityConfig {
            min_finished_thickness: Some(scalar("0.6")),
            preferred_min_finished_thickness: Some(scalar("0.8")),
            preferred_max_finished_thickness: Some(scalar("1.6")),
            max_finished_thickness: Some(scalar("2.4")),
            max_copper_layers: Some(layers),
            preferred_max_copper_layers: Some(layers.min(4)),
            cost_escalation_copper_layers: Some(layers.min(6)),
            min_copper_weight_oz: Some(scalar("0.5")),
            preferred_min_copper_weight_oz: Some(scalar("1.0")),
            preferred_max_copper_weight_oz: Some(scalar("1.0")),
            cost_escalation_copper_weight_oz: Some(scalar("2.0")),
            max_copper_weight_oz: Some(scalar("2.0")),
            min_dielectric_thickness: Some(scalar("0.05")),
            preferred_min_dielectric_thickness: Some(scalar("0.10")),
            cost_escalation_min_dielectric_thickness: Some(scalar("0.075")),
            ..FabricationCapabilityConfig::default()
        },
        drilling: DrillCapability {
            minimum_mechanical_drill: Some(drill),
            minimum_laser_drill: Some(scalar("0.10")),
            minimum_routed_slot: Some(scalar("0.60")),
            minimum_annular_ring: Some(annular),
            maximum_mechanical_aspect_ratio: Some(scalar("8")),
            maximum_laser_aspect_ratio: Some(scalar("1")),
            supported_via_processes: vec!["plated-through".into()],
        },
        imaging: ImagingCapability {
            minimum_trace_width: Some(trace),
            minimum_spacing: Some(spacing),
            minimum_copper_to_edge: Some(scalar("0.30")),
            minimum_mask_dam: Some(scalar("0.10")),
            minimum_legend_width: Some(scalar("0.15")),
            registration_tolerance: Some(scalar("0.10")),
            controlled_impedance: true,
        },
        panel_assembly: PanelAssemblyCapability {
            minimum_rail_width: Some(scalar("5")),
            minimum_web_width: Some(scalar("2")),
            minimum_tooling_hole: Some(scalar("2")),
            minimum_fiducial_diameter: Some(scalar("1")),
            maximum_component_height: Some(scalar("15")),
            minimum_stencil_area_ratio: Some(scalar("0.66")),
        },
        surface_finishes: vec!["enig".into(), "lead-free-hasl".into(), "osp".into()],
        enforcement,
    }
}

#[cfg(test)]
/// Check built-in content identity, invalid overrides and proof failures.
mod tests {
    use super::*;

    /// Each example identifies its limitations and admits its declared bounds.
    #[test]
    fn builtins_are_valid_digestible_and_visibly_not_warranties() {
        for profile in [
            opinionated_prototype_profile(),
            mainstream_profile(),
            hdi_profile(),
        ] {
            profile.validate().unwrap();
            assert_eq!(profile.class, CapabilityProfileClass::ExampleNotWarranty);
            assert!(profile.notice.contains("confirm"));
            assert!(profile.digest().unwrap().starts_with("sha256:"));
        }
    }

    /// Built-in check identifiers must resolve in the default native plan.
    /// User-defined profiles can still reference an external registry.
    #[test]
    fn builtins_use_default_selectors() {
        let plan = crate::default_checks()
            .iter()
            .map(|check| check.slug())
            .collect::<Vec<_>>();
        for profile in [
            opinionated_prototype_profile(),
            mainstream_profile(),
            hdi_profile(),
        ] {
            assert_eq!(profile.revision, "2");
            assert_eq!(profile.enforcement.len(), 18);
            assert_eq!(
                profile.enforcement["imaging.registration_tolerance"],
                ["layer-registration-tolerance"]
            );
            for (field, checks) in profile.enforcement {
                for check in checks {
                    assert!(plan.contains(&check), "{} {field} {check}", profile.id);
                }
            }
        }
    }

    /// A change to an exact length must change the recorded policy identity.
    #[test]
    fn profile_mutation_changes_digest() {
        let base = opinionated_prototype_profile();
        let mut changed = base.clone();
        changed.imaging.minimum_spacing = Some(scalar("0.16"));

        assert_ne!(base.digest().unwrap(), changed.digest().unwrap());
    }
    /// The logarithm addition identity gives zero. A failed proof of its
    /// sign cannot admit a positive mask dam.
    #[test]
    fn unresolved_limit_requires_a_positive_certificate() {
        let mut profile = opinionated_prototype_profile();
        let left = (Scalar::e() * Scalar::pi()).ln().unwrap();
        let right = Scalar::e().ln().unwrap() + Scalar::pi().ln().unwrap();
        let value = right - left;
        assert!(matches!(
            hyperlimit::compare_reals(&value, &Scalar::zero(), crate::PREDICATE_POLICY),
            hyperlimit::PredicateOutcome::Unknown { .. }
        ));
        profile.imaging.minimum_mask_dam = Some(value);
        assert!(matches!(
            profile.validate(),
            Err(CapabilityProfileError::Undecided {
                field: "imaging.minimum_mask_dam",
                against: "0",
                needed: RefinementNeed::RealRefinement,
                stage: Escalation::Undecided,
            })
        ));
    }

    /// Retain a real check name beside the blank one to catch partial acceptance.
    #[test]
    fn enforcement_requires_nonblank_fields_and_checks() {
        let mut profile = opinionated_prototype_profile();
        for (field, ids) in [
            ("imaging.minimum_mask_dam", vec![]),
            (
                "imaging.minimum_mask_dam",
                vec!["solder-mask-sliver".into(), " ".into()],
            ),
            (" ", vec!["stackup-readiness".into()]),
        ] {
            profile.enforcement.insert(field.into(), ids);
            assert!(profile.validate().is_err(), "{field}");
            profile = opinionated_prototype_profile();
        }
        profile.enforcement.clear();
        assert!(profile.validate().is_err());
    }

    /// Incomplete ranges still require ordered endpoints and physical dimensions.
    #[test]
    fn stackup_limits_are_checked_before_board_comparison() {
        for fault in ["reversed", "negative", "zero_layers", "loss", "preferred"] {
            let mut profile = opinionated_prototype_profile();
            match fault {
                "reversed" => profile.stackup.min_finished_thickness = Some(Scalar::from(5)),
                "negative" => profile.stackup.min_dielectric_thickness = Some(-Scalar::one()),
                "zero_layers" => profile.stackup.max_copper_layers = Some(0),
                "loss" => profile.stackup.max_loss_tangent = Some(-Scalar::one()),
                _ => profile.stackup.preferred_max_copper_weight_oz = Some(Scalar::from(4)),
            }
            assert!(profile.validate().is_err(), "{fault}");
        }
    }

    /// A prior denial belongs to its shared solver scope. Fresh work can retry.
    #[test]
    fn profile_admission_observes_solver_denial_and_recovers() {
        use hypersolve::work_budget::{self, WorkBudget, WorkKind};
        let profile = opinionated_prototype_profile();
        let outcome = work_budget::with_budget(WorkBudget::ZERO, || {
            let denial = work_budget::consume(WorkKind::RootRefinement, 1).unwrap_err();
            assert_eq!(
                profile.validate(),
                Err(CapabilityProfileError::WorkDenied(denial))
            );
        });
        assert!(outcome.result.is_err());
        profile.validate().unwrap();
    }

    /// Degenerate bounds, zero loss and signed temperatures are valid.
    /// Removing preferred bounds must still compare both hard endpoints.
    #[test]
    fn sparse_and_equal_stackup_ranges() {
        let mut profile = opinionated_prototype_profile();
        profile.stackup = FabricationCapabilityConfig {
            min_finished_thickness: Some(Scalar::one()),
            max_finished_thickness: Some(Scalar::one()),
            min_tg_c: Some(-Scalar::one()),
            max_loss_tangent: Some(Scalar::zero()),
            ..Default::default()
        };
        profile.validate().unwrap();
        profile.stackup.min_finished_thickness = Some(Scalar::from(2));
        assert_eq!(
            profile.validate(),
            Err(CapabilityProfileError::Reversed {
                lower: "stackup.min_finished_thickness",
                upper: "stackup.max_finished_thickness",
            })
        );
        profile.stackup.min_finished_thickness = Some((Scalar::e() * Scalar::pi()).ln().unwrap());
        profile.stackup.max_finished_thickness =
            Some(Scalar::e().ln().unwrap() + Scalar::pi().ln().unwrap());
        assert!(matches!(
            profile.validate(),
            Err(CapabilityProfileError::Undecided {
                field: "stackup.min_finished_thickness",
                against: "stackup.max_finished_thickness",
                ..
            })
        ));
    }

    /// Cancellation applies even without an attempted promotion or refinement.
    #[test]
    fn cancelled_profile_can_be_rechecked() {
        use hypersolve::work_budget::{self, CancellationToken, WorkBudget, WorkKind};
        let token = CancellationToken::new();
        let profile = mainstream_profile();
        token.cancel();
        let outcome = work_budget::with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            assert!(
                matches!(profile.validate(), Err(CapabilityProfileError::WorkDenied(error))
                if error.kind() == WorkKind::Cancellation)
            );
        });
        assert_eq!(outcome.result.unwrap_err().kind(), WorkKind::Cancellation);
        profile.validate().unwrap();
    }

    /// Finishes and per-field check names have set semantics. A digest
    /// identifies even a malformed profile and cannot replace validation.
    #[test]
    fn digest_is_independent_of_validation() {
        let mut profile = hdi_profile();
        let original = profile.digest().unwrap();
        profile.surface_finishes.reverse();
        profile.surface_finishes.push("osp".into());
        let checks = profile
            .enforcement
            .get_mut("imaging.minimum_mask_dam")
            .unwrap();
        checks.push(checks[0].clone());
        assert_eq!(profile.digest().unwrap(), original);
        profile.imaging.minimum_mask_dam = Some(Scalar::zero());
        assert_ne!(profile.digest().unwrap(), original);
        assert_eq!(
            profile.validate(),
            Err(CapabilityProfileError::NonPositive(
                "imaging.minimum_mask_dam"
            ))
        );
    }
}
