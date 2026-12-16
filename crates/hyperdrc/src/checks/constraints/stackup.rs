//! Stackup checks use declared layer order and explicit project limits.
//! Built-in profiles are static review thresholds. Confirm service limits
//! and actual construction with the fabricator before release.

use std::cmp::Ordering;
use std::collections::BTreeSet;

use crate::Scalar;
use crate::constraint_policy::{
    FabricationCapabilityConfig, StackupConfig, StackupLayerConfig, StackupLayerKind, SurfaceFinish,
};
use crate::kicad::BoardModel;
use crate::report::{Severity, Violation};
use crate::scalar::{scalar, try_compare};

/// Compare declared copper counts and names with available layers, then
/// check process metadata and configured fabrication limits. A missing
/// stackup skips this pass. Out-of-range values and incomplete declarations
/// trigger review warnings. An undecided STRICT comparison produces a blocking
/// `geometry-uncertainty` finding without erasing independent warnings.
/// Empty results do not establish manufacturability or trace impedance.
pub fn stackup_readiness(stackup: Option<&StackupConfig>, boards: &[BoardModel]) -> Vec<Violation> {
    let Some(stackup) = stackup else {
        return Vec::new();
    };

    let mut violations = Vec::new();
    let configured_copper_layers = stackup
        .layers
        .iter()
        .filter(|layer| layer.kind == StackupLayerKind::Copper)
        .collect::<Vec<_>>();
    let parsed_layers = parsed_copper_layers(boards);

    if let Some(expected) = stackup.copper_layer_count {
        let configured_count = configured_copper_layers.len();
        if configured_count > 0 && configured_count != expected {
            violations.push(Violation::new(
                "stackup-readiness",
                Severity::Warning,
                vec!["stackup:config".to_string()],
                None,
                Vec::new(),
                Vec::new(),
                Some(format!(
                    "stackup declares {expected} copper layer(s), but lists {configured_count} copper layer object(s)"
                )),
            ));
        }

        if !parsed_layers.is_empty() && parsed_layers.len() != expected {
            violations.push(Violation::new(
                "stackup-readiness",
                Severity::Warning,
                parsed_layers.iter().cloned().collect(),
                None,
                Vec::new(),
                Vec::new(),
                Some(format!(
                    "stackup declares {expected} copper layer(s), but parsed KiCad copper uses {} layer(s)",
                    parsed_layers.len()
                )),
            ));
        }
    }

    for layer in &configured_copper_layers {
        if layer.name.trim().is_empty() {
            violations.push(Violation::new(
                "stackup-readiness",
                Severity::Warning,
                vec!["stackup:config".to_string()],
                None,
                Vec::new(),
                Vec::new(),
                Some("stackup copper layer is missing a layer name".to_string()),
            ));
        }
        if layer.copper_weight_oz.is_none() {
            violations.push(Violation::new(
                "stackup-readiness",
                Severity::Warning,
                vec![format!("stackup:{}", layer.name)],
                None,
                Vec::new(),
                Vec::new(),
                Some(format!(
                    "stackup copper layer {} is missing copper_weight_oz",
                    layer.name
                )),
            ));
        }
    }

    if !parsed_layers.is_empty() {
        for layer in &configured_copper_layers {
            if !layer.name.trim().is_empty() && !parsed_layers.contains(&layer.name) {
                violations.push(Violation::new(
                    "stackup-readiness",
                    Severity::Warning,
                    vec![format!("stackup:{}", layer.name)],
                    None,
                    Vec::new(),
                    Vec::new(),
                    Some(format!(
                        "stackup copper layer {} was not found in parsed KiCad copper",
                        layer.name
                    )),
                ));
            }
        }
    }

    if stackup.finished_thickness.is_some()
        && stackup
            .layers
            .iter()
            .filter(|layer| {
                matches!(
                    layer.kind,
                    StackupLayerKind::Dielectric
                        | StackupLayerKind::Core
                        | StackupLayerKind::Prepreg
                )
            })
            .all(|layer| layer.dielectric_thickness.is_none())
    {
        violations.push(Violation::new(
            "stackup-readiness",
            Severity::Warning,
            vec!["stackup:config".to_string()],
            None,
            Vec::new(),
            Vec::new(),
            Some(
                "stackup declares finished_thickness but no dielectric/core/prepreg thickness entries"
                    .to_string(),
            ),
        ));
    }

    violations.extend(stackup_process_metadata_readiness(stackup));
    violations.extend(stackup_fabrication_capability_readiness(
        stackup,
        &configured_copper_layers,
    ));

    violations
}

/// Compare one declared value with a process requirement or capability
/// limit. On refusal retain the field and layer so the report identifies
/// which decision is missing even if several settings are unresolved.
fn stackup_order(
    value: &Scalar,
    limit: &Scalar,
    field: &str,
    layer: Option<&str>,
    violations: &mut Vec<Violation>,
) -> Option<Ordering> {
    match try_compare(value, limit) {
        Ok(order) => Some(order),
        Err(mut error) => {
            error.detail = format!("{field}: {}", error.detail);
            violations.push(crate::checks::geometry_uncertainty_violation(
                "stackup-readiness",
                vec![format!("stackup:{}", layer.unwrap_or("config"))],
                error,
            ));
            None
        }
    }
}

/// Check process labels, HASL planarity risk and the controlled-stack
/// sign requirements. Missing values warn, while undecided signs block.
fn stackup_process_metadata_readiness(stackup: &StackupConfig) -> Vec<Violation> {
    let mut violations = Vec::new();
    if is_blank(stackup.material_family.as_deref()) {
        violations.push(stackup_metadata_violation(
            "stackup material_family is missing; review laminate family before fabrication release",
        ));
    }
    if stackup.surface_finish.is_none() {
        violations.push(stackup_metadata_violation(
            "stackup surface_finish is missing; review HASL/ENIG/ENEPIG/OSP/contact finish selection before fabrication release",
        ));
    }
    if is_blank(stackup.soldermask_color.as_deref()) {
        violations.push(stackup_metadata_violation(
            "stackup soldermask_color is missing; review mask color and process assumptions before release",
        ));
    }
    if is_blank(stackup.soldermask_process.as_deref()) {
        violations.push(stackup_metadata_violation(
            "stackup soldermask_process is missing; review LPI/dry-film/process assumptions before release",
        ));
    }
    if is_blank(stackup.target_ipc_class.as_deref()) {
        violations.push(stackup_metadata_violation(
            "stackup target_ipc_class is missing; review IPC class or fabricator acceptance class before release",
        ));
    }
    if is_blank(stackup.fabricator_profile.as_deref()) {
        violations.push(stackup_metadata_violation(
            "stackup fabricator_profile is missing; review selected fabricator capability profile before release",
        ));
    }

    if matches!(
        stackup.surface_finish,
        Some(SurfaceFinish::Hasl | SurfaceFinish::LeadFreeHasl)
    ) && stackup.impedance_controlled == Some(true)
    {
        violations.push(stackup_metadata_violation(
            "stackup combines HASL-style finish with impedance_controlled=true; review finish planarity and controlled-impedance fabrication notes",
        ));
    }
    if stackup.impedance_controlled == Some(true) {
        if stackup
            .material_dielectric_constant
            .as_ref()
            .is_none_or(|value| {
                stackup_order(
                    value,
                    &Scalar::zero(),
                    "material_dielectric_constant",
                    None,
                    &mut violations,
                )
                .is_some_and(Ordering::is_le)
            })
        {
            violations.push(stackup_metadata_violation(
                "stackup impedance_controlled=true but material_dielectric_constant is missing or invalid; review laminate Dk before impedance release",
            ));
        }
        if stackup.material_loss_tangent.as_ref().is_none_or(|value| {
            stackup_order(
                value,
                &Scalar::zero(),
                "material_loss_tangent",
                None,
                &mut violations,
            )
            .is_some_and(Ordering::is_lt)
        }) {
            violations.push(stackup_metadata_violation(
                "stackup impedance_controlled=true but material_loss_tangent is missing or invalid; review laminate Df before impedance release",
            ));
        }
    }

    violations
}

/// Attribute a metadata or capability warning to configuration without board markers.
fn stackup_metadata_violation(message: &str) -> Violation {
    Violation::new(
        "stackup-readiness",
        Severity::Warning,
        vec!["stackup:config".to_string()],
        None,
        Vec::new(),
        Vec::new(),
        Some(message.to_string()),
    )
}

/// Direction and applicability of a numeric fabrication limit. Preferred
/// and cost checks retain the hard bound on the same side, when configured.
#[derive(Clone, Copy)]
enum Limit<'a> {
    /// Warn strictly below the service floor.
    Minimum,
    /// Warn strictly above the service ceiling.
    Maximum,
    /// Warn below the preferred floor but still at or above the service floor.
    PreferredMinimum(
        /// Inclusive service floor below which only the hard warning applies.
        Option<&'a Scalar>,
    ),
    /// Warn above the preferred ceiling but still at or below the service ceiling.
    PreferredMaximum(
        /// Inclusive service ceiling above which only the hard warning applies.
        Option<&'a Scalar>,
    ),
    /// Flag thin dielectrics for a quote within the service range.
    CostMinimum(
        /// Optional minimum dielectric thickness permitted by the service.
        Option<&'a Scalar>,
    ),
    /// Flag heavy copper for a quote within the service range.
    CostMaximum(
        /// Optional maximum copper weight permitted by the service.
        Option<&'a Scalar>,
    ),
}

/// One named setting from the resolved profile. Borrow limits so repeated
/// layer checks do not clone scalars or lose the original field identity.
#[derive(Clone, Copy)]
struct Threshold<'a> {
    /// Rule-deck key used to identify a refused comparison.
    field: &'static str,
    /// Missing settings do not impose a limit.
    value: Option<&'a Scalar>,
    /// Side, warning category and any applicable service bound.
    kind: Limit<'a>,
}

impl Threshold<'_> {
    /// Test the threshold first, then the service bound only on a strict
    /// excursion. Require both orders before issuing a conditional warning.
    fn check(
        self,
        profile: &str,
        property: &str,
        reading: Option<&Scalar>,
        layer: Option<&StackupLayerConfig>,
        violations: &mut Vec<Violation>,
    ) {
        let (Some(value), Some(limit)) = (reading, self.value) else {
            return;
        };
        let layer_name = layer.map(|layer| layer.name.as_str());
        let preferred = "; review cost-escalation or special-process requirements";
        let quote = "; review quote class and fabrication lead time";
        let (outside, service, kind, note) = match self.kind {
            Limit::Minimum => (Ordering::Less, None, "minimum", ""),
            Limit::Maximum => (Ordering::Greater, None, "maximum", ""),
            Limit::PreferredMinimum(bound) => {
                (Ordering::Less, bound, "preferred minimum", preferred)
            }
            Limit::PreferredMaximum(bound) => {
                (Ordering::Greater, bound, "preferred maximum", preferred)
            }
            Limit::CostMinimum(bound) => {
                (Ordering::Less, bound, "cost-escalation threshold", quote)
            }
            Limit::CostMaximum(bound) => {
                (Ordering::Greater, bound, "cost-escalation threshold", quote)
            }
        };
        if stackup_order(value, limit, self.field, layer_name, violations) != Some(outside) {
            return;
        }
        if let Some(bound) = service
            && stackup_order(value, bound, self.field, layer_name, violations)
                .is_none_or(|order| order == outside)
        {
            return;
        }
        let direction = if outside.is_lt() { "below" } else { "above" };
        let value = value.diagnostic_decimal(-256);
        let limit = limit.diagnostic_decimal(-256);
        let message = if let Some(layer) = layer {
            let material = if layer.kind == StackupLayerKind::Copper {
                "copper"
            } else {
                "dielectric"
            };
            format!(
                "stackup {material} layer {} has {property} {value:#.6} {direction} fabricator profile {profile} {kind} {limit:#.6}{note}",
                layer.name
            )
        } else {
            format!(
                "stackup {property} {value:#.6} is {direction} fabricator profile {profile} {kind} {limit:#.6}{note}"
            )
        };
        violations.push(stackup_metadata_violation(&message));
    }
}

/// Check service limits first within each group. A preferred or quote
/// warning requires proof that the corresponding hard bound permits it.
/// Compare only present value/limit pairs. Copper counts use listed entries.
fn stackup_fabrication_capability_readiness(
    stackup: &StackupConfig,
    configured_copper_layers: &[&StackupLayerConfig],
) -> Vec<Violation> {
    let Some((label, capability)) = resolved_fabrication_capability(stackup) else {
        return Vec::new();
    };

    let mut violations = Vec::new();
    /// Bind the actual configuration field and its diagnostic name together.
    macro_rules! threshold {
        ($name:ident, $kind:ident $(, $service:ident)?) => {
            Threshold {
                field: stringify!($name),
                value: capability.$name.as_ref(),
                kind: Limit::$kind $((capability.$service.as_ref()))?,
            }
        };
    }

    for rule in [
        threshold!(min_finished_thickness, Minimum),
        threshold!(max_finished_thickness, Maximum),
        threshold!(
            preferred_min_finished_thickness,
            PreferredMinimum,
            min_finished_thickness
        ),
        threshold!(
            preferred_max_finished_thickness,
            PreferredMaximum,
            max_finished_thickness
        ),
    ] {
        rule.check(
            &label,
            "finished_thickness",
            stackup.finished_thickness.as_ref(),
            None,
            &mut violations,
        );
    }
    if let Some(max_copper_layers) = capability.max_copper_layers {
        let configured_count = configured_copper_layers.len();
        if configured_count > max_copper_layers {
            violations.push(stackup_metadata_violation(&format!(
                "fabricator profile {} supports up to {max_copper_layers} copper layer(s), but stackup lists {configured_count}",
                label
            )));
        }
    }
    let configured_count = configured_copper_layers.len();
    if let Some(preferred_max_copper_layers) = capability.preferred_max_copper_layers
        && configured_count > preferred_max_copper_layers
        && capability
            .max_copper_layers
            .is_none_or(|maximum| configured_count <= maximum)
    {
        violations.push(stackup_metadata_violation(&format!(
                "fabricator profile {} preferred service supports up to {preferred_max_copper_layers} copper layer(s), but stackup lists {configured_count}; review cost-escalation or advanced-service selection",
                label
            )));
    }
    if let Some(cost_escalation_copper_layers) = capability.cost_escalation_copper_layers
        && configured_count > cost_escalation_copper_layers
        && capability
            .max_copper_layers
            .is_none_or(|maximum| configured_count <= maximum)
    {
        violations.push(stackup_metadata_violation(&format!(
                "fabricator profile {} cost-escalation threshold is {cost_escalation_copper_layers} copper layer(s), but stackup lists {configured_count}; review quote class and fabrication lead time",
                label
            )));
    }

    for layer in configured_copper_layers {
        for rule in [
            threshold!(min_copper_weight_oz, Minimum),
            threshold!(max_copper_weight_oz, Maximum),
            threshold!(
                preferred_min_copper_weight_oz,
                PreferredMinimum,
                min_copper_weight_oz
            ),
            threshold!(
                preferred_max_copper_weight_oz,
                PreferredMaximum,
                max_copper_weight_oz
            ),
            threshold!(
                cost_escalation_copper_weight_oz,
                CostMaximum,
                max_copper_weight_oz
            ),
        ] {
            rule.check(
                &label,
                "copper_weight_oz",
                layer.copper_weight_oz.as_ref(),
                Some(layer),
                &mut violations,
            );
        }
    }
    for rule in [
        threshold!(min_dielectric_thickness, Minimum),
        threshold!(
            preferred_min_dielectric_thickness,
            PreferredMinimum,
            min_dielectric_thickness
        ),
        threshold!(
            cost_escalation_min_dielectric_thickness,
            CostMinimum,
            min_dielectric_thickness
        ),
    ] {
        if rule.value.is_none() {
            continue;
        }
        for layer in stackup.layers.iter().filter(|layer| {
            matches!(
                layer.kind,
                StackupLayerKind::Dielectric | StackupLayerKind::Core | StackupLayerKind::Prepreg
            )
        }) {
            rule.check(
                &label,
                "dielectric_thickness",
                layer.dielectric_thickness.as_ref(),
                Some(layer),
                &mut violations,
            );
        }
    }

    for (property, value, rule) in [
        (
            "material_dielectric_constant",
            &stackup.material_dielectric_constant,
            threshold!(min_dielectric_constant, Minimum),
        ),
        (
            "material_dielectric_constant",
            &stackup.material_dielectric_constant,
            threshold!(max_dielectric_constant, Maximum),
        ),
        (
            "material_loss_tangent",
            &stackup.material_loss_tangent,
            threshold!(max_loss_tangent, Maximum),
        ),
        (
            "material_tg_c",
            &stackup.material_tg_c,
            threshold!(min_tg_c, Minimum),
        ),
    ] {
        rule.check(&label, property, value.as_ref(), None, &mut violations);
    }
    violations
}

/// Start with the named built-in limits and replace only explicitly
/// supplied fields. An unknown profile needs at least one custom limit.
/// Preserve its original label for findings, using `custom` if omitted.
fn resolved_fabrication_capability(
    stackup: &StackupConfig,
) -> Option<(String, FabricationCapabilityConfig)> {
    let custom = &stackup.fabrication_capability;
    let Some((label, mut capability)) = stackup
        .fabricator_profile
        .as_deref()
        .and_then(builtin_fabrication_capability)
    else {
        return (custom != &FabricationCapabilityConfig::default()).then(|| {
            (
                stackup
                    .fabricator_profile
                    .clone()
                    .unwrap_or_else(|| "custom".into()),
                custom.clone(),
            )
        });
    };
    capability.min_finished_thickness = custom
        .min_finished_thickness
        .clone()
        .or(capability.min_finished_thickness);
    capability.preferred_min_finished_thickness = custom
        .preferred_min_finished_thickness
        .clone()
        .or(capability.preferred_min_finished_thickness);
    capability.preferred_max_finished_thickness = custom
        .preferred_max_finished_thickness
        .clone()
        .or(capability.preferred_max_finished_thickness);
    capability.max_finished_thickness = custom
        .max_finished_thickness
        .clone()
        .or(capability.max_finished_thickness);
    capability.max_copper_layers = custom.max_copper_layers.or(capability.max_copper_layers);
    capability.preferred_max_copper_layers = custom
        .preferred_max_copper_layers
        .or(capability.preferred_max_copper_layers);
    capability.cost_escalation_copper_layers = custom
        .cost_escalation_copper_layers
        .or(capability.cost_escalation_copper_layers);
    capability.min_copper_weight_oz = custom
        .min_copper_weight_oz
        .clone()
        .or(capability.min_copper_weight_oz);
    capability.preferred_min_copper_weight_oz = custom
        .preferred_min_copper_weight_oz
        .clone()
        .or(capability.preferred_min_copper_weight_oz);
    capability.preferred_max_copper_weight_oz = custom
        .preferred_max_copper_weight_oz
        .clone()
        .or(capability.preferred_max_copper_weight_oz);
    capability.cost_escalation_copper_weight_oz = custom
        .cost_escalation_copper_weight_oz
        .clone()
        .or(capability.cost_escalation_copper_weight_oz);
    capability.max_copper_weight_oz = custom
        .max_copper_weight_oz
        .clone()
        .or(capability.max_copper_weight_oz);
    capability.min_dielectric_thickness = custom
        .min_dielectric_thickness
        .clone()
        .or(capability.min_dielectric_thickness);
    capability.preferred_min_dielectric_thickness = custom
        .preferred_min_dielectric_thickness
        .clone()
        .or(capability.preferred_min_dielectric_thickness);
    capability.cost_escalation_min_dielectric_thickness = custom
        .cost_escalation_min_dielectric_thickness
        .clone()
        .or(capability.cost_escalation_min_dielectric_thickness);
    capability.min_dielectric_constant = custom
        .min_dielectric_constant
        .clone()
        .or(capability.min_dielectric_constant);
    capability.max_dielectric_constant = custom
        .max_dielectric_constant
        .clone()
        .or(capability.max_dielectric_constant);
    capability.max_loss_tangent = custom
        .max_loss_tangent
        .clone()
        .or(capability.max_loss_tangent);
    capability.min_tg_c = custom.min_tg_c.clone().or(capability.min_tg_c);
    Some((label, capability))
}

/// Match trimmed ASCII-insensitive service names, returning a canonical
/// label and exact decimal thresholds. Only the defined-impedance profile
/// supplies built-in laminate property ranges.
fn builtin_fabrication_capability(profile: &str) -> Option<(String, FabricationCapabilityConfig)> {
    /// Parse a source literal without first rounding to binary floating point.
    macro_rules! exact {
        ($value:literal) => {
            scalar(stringify!($value))
        };
    }
    /// Omitted material limits stay absent.
    macro_rules! optional_exact {
        () => {
            None
        };
        ($value:literal) => {
            Some(exact!($value))
        };
    }
    /// Assign each profile row to the same fields used by JSON overrides.
    macro_rules! capability {
        (
            $label:literal,
            thickness: [$min_thickness:literal, $preferred_min_thickness:literal, $preferred_max_thickness:literal, $max_thickness:literal],
            layers: [$preferred_layers:literal, $cost_layers:literal, $max_layers:literal],
            copper: [$min_copper:literal, $preferred_min_copper:literal, $preferred_max_copper:literal, $cost_copper:literal, $max_copper:literal],
            dielectric: [$min_dielectric:literal, $preferred_min_dielectric:literal, $cost_dielectric:literal]
            $(, material: [$min_dk:literal, $max_dk:literal, $max_df:literal, $min_tg:literal])?
        ) => {
            ($label.into(),FabricationCapabilityConfig {
                min_finished_thickness: Some(exact!($min_thickness)),
                preferred_min_finished_thickness: Some(exact!($preferred_min_thickness)),
                preferred_max_finished_thickness: Some(exact!($preferred_max_thickness)),
                max_finished_thickness: Some(exact!($max_thickness)),
                preferred_max_copper_layers: Some($preferred_layers),
                cost_escalation_copper_layers: Some($cost_layers),
                max_copper_layers: Some($max_layers),
                min_copper_weight_oz: Some(exact!($min_copper)),
                preferred_min_copper_weight_oz: Some(exact!($preferred_min_copper)),
                preferred_max_copper_weight_oz: Some(exact!($preferred_max_copper)),
                cost_escalation_copper_weight_oz: Some(exact!($cost_copper)),
                max_copper_weight_oz: Some(exact!($max_copper)),
                min_dielectric_thickness: Some(exact!($min_dielectric)),
                preferred_min_dielectric_thickness: Some(exact!($preferred_min_dielectric)),
                cost_escalation_min_dielectric_thickness: Some(exact!($cost_dielectric)),
                min_dielectric_constant: optional_exact!($($min_dk)?),
                max_dielectric_constant: optional_exact!($($max_dk)?),
                max_loss_tangent: optional_exact!($($max_df)?),
                min_tg_c: optional_exact!($($min_tg)?),
            })
        };
    }

    let normalized = profile.trim().to_ascii_lowercase();
    match normalized.as_str() {
        "prototype-fab" => Some(
            capability!("prototype-fab", thickness: [0.6, 0.8, 1.6, 2.4], layers: [2, 4, 4], copper: [0.5, 1.0, 1.0, 2.0, 2.0], dielectric: [0.05, 0.10, 0.075]),
        ),
        "standard-fab" => Some(
            capability!("standard-fab", thickness: [0.4, 0.8, 2.0, 3.2], layers: [4, 6, 8], copper: [0.33, 0.5, 2.0, 2.0, 3.0], dielectric: [0.04, 0.075, 0.05]),
        ),
        "jlcpcb-economy" | "jlcpcb-basic" => Some(
            capability!("jlcpcb-economy", thickness: [0.6, 0.8, 1.6, 2.0], layers: [2, 4, 4], copper: [1.0, 1.0, 1.0, 1.0, 2.0], dielectric: [0.075, 0.10, 0.075]),
        ),
        "jlcpcb-standard" => Some(
            capability!("jlcpcb-standard", thickness: [0.4, 0.8, 2.0, 3.2], layers: [4, 6, 6], copper: [0.5, 1.0, 2.0, 2.0, 3.0], dielectric: [0.04, 0.075, 0.05]),
        ),
        "jlcpcb-advanced" => Some(
            capability!("jlcpcb-advanced", thickness: [0.2, 0.6, 2.4, 4.0], layers: [8, 10, 12], copper: [0.25, 0.5, 3.0, 3.0, 4.0], dielectric: [0.025, 0.05, 0.035]),
        ),
        "pcbway-standard" => Some(
            capability!("pcbway-standard", thickness: [0.4, 0.8, 2.4, 3.2], layers: [6, 10, 14], copper: [0.5, 1.0, 2.0, 3.0, 8.0], dielectric: [0.04, 0.075, 0.05]),
        ),
        "pcbway-advanced" => Some(
            capability!("pcbway-advanced", thickness: [0.2, 0.6, 3.2, 4.5], layers: [16, 20, 30], copper: [0.25, 0.5, 3.0, 4.0, 8.0], dielectric: [0.025, 0.05, 0.035]),
        ),
        "eurocircuits-pcb-proto" | "eurocircuits-standard" => Some(
            capability!("eurocircuits-pcb-proto", thickness: [0.8, 1.0, 1.6, 2.4], layers: [2, 4, 4], copper: [0.5, 1.0, 1.0, 2.0, 2.0], dielectric: [0.075, 0.10, 0.075]),
        ),
        "eurocircuits-standard-pool" => Some(
            capability!("eurocircuits-standard-pool", thickness: [0.5, 0.8, 2.0, 3.2], layers: [4, 6, 8], copper: [0.5, 1.0, 1.0, 2.0, 2.0], dielectric: [0.05, 0.075, 0.05]),
        ),
        "eurocircuits-defined-impedance" => Some(
            capability!("eurocircuits-defined-impedance", thickness: [0.5, 0.8, 2.4, 3.2], layers: [6, 8, 12], copper: [0.5, 1.0, 2.0, 2.0, 3.0], dielectric: [0.04, 0.075, 0.05], material: [3.0, 4.8, 0.025, 130.0]),
        ),
        "advanced-fab" => Some(
            capability!("advanced-fab", thickness: [0.2, 0.6, 3.2, 4.0], layers: [8, 10, 12], copper: [0.25, 0.5, 3.0, 3.0, 4.0], dielectric: [0.025, 0.05, 0.035]),
        ),
        _ => None,
    }
}

/// Treat missing and whitespace-only process labels as absent.
fn is_blank(value: Option<&str>) -> bool {
    value.is_none_or(|value| value.trim().is_empty())
}

/// Collect distinct layer spellings from copper features across all supplied boards.
fn parsed_copper_layers(boards: &[BoardModel]) -> BTreeSet<String> {
    boards
        .iter()
        .flat_map(|board| board.copper.iter().map(|feature| feature.layer.clone()))
        .collect()
}
