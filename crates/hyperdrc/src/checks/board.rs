//! Board-level checks that need nets, drills, vias, or panel features.
//!
//! Reliability note: many board-level checks infer intent from net names,
//! component-like copper geometry, or parsed KiCad features. These areas are
//! suspect for false positives and false negatives on unusual naming schemes,
//! custom footprints, filled zones, and panel drawings; release decisions should
//! double-check the source board and fabrication notes.

use super::drill::keepout::DiskReview;
use super::minimum_bounding_dimension;
use std::collections::{BTreeSet, HashMap};

pub(super) mod edge;
/// Review outside copper, inset bands and edge stitching on selected layers.
pub use edge::{
    board_edge_exposure, board_edge_exposure_with_grid, edge_copper_pullback_readiness,
    edge_copper_pullback_readiness_with_grid, edge_stitching_readiness,
    edge_stitching_readiness_with_grid, high_speed_edge_readiness,
    high_speed_edge_readiness_with_grid,
};
mod traces;
/// Review angles between segment anchors at native overlap centers.
pub use traces::trace_junction_acid_trap_readiness;
mod clearance;
/// Check same-layer spacing between inferred card-edge contacts.
pub use clearance::gold_finger_spacing_readiness;
/// Review same-layer gaps between named copper and neighboring nets or unassigned features.
pub use clearance::net_spacing;
/// Compare copper against artwork, supplied drills and non-plated board holes.
pub use clearance::panelization_clearance;
/// Screen all layer pairs for copper within the registration tolerance.
pub use clearance::registration_tolerance;
mod connectivity;
/// Review both differential sides for local same-layer ground.
pub use connectivity::differential_pair_return_readiness;
/// Check each zone component for a direct same-net anchor.
pub use connectivity::orphaned_zone_readiness;
/// Count connected pieces of same-net material on each layer.
pub use connectivity::same_net_island_readiness;

mod fingers;
/// Screen board and supplied drills against likely contact copper.
pub use fingers::gold_finger_drill_keepout_readiness;
/// Compare likely contact pads and segments to the outline.
pub use fingers::gold_finger_edge_readiness;
/// Flag via copper on likely contact nets.
pub use fingers::gold_finger_readiness;
mod ipc;
mod lands;
/// Review narrow same-net segment entries into pads or vias.
pub use lands::teardrop_readiness;
/// Review via copper overlapping same-net pads on selected layers.
pub use lands::via_in_pad_readiness;
mod net_layers;
/// Review via presence on multilayer signal nets.
pub use net_layers::controlled_impedance_readiness;
/// Review via redundancy on multilayer power nets.
pub use net_layers::high_current_readiness;
/// Look for a zone on each selected power net.
pub use net_layers::power_plane_readiness;
/// Review selected high-speed nets for board-wide ground-zone presence.
pub use net_layers::reference_plane_readiness;
/// Find uncovered high-speed copper across selected ground zones.
pub use net_layers::reference_plane_void_readiness;
mod pairs;
/// Check inferred mate presence and layer agreement.
pub use pairs::differential_pair_readiness;
/// Review the nearest opposite-side gap per pair and layer.
pub use pairs::differential_pair_spacing_readiness;
/// Check inferred via counts and layer coverage.
pub use pairs::differential_pair_via_symmetry_readiness;
mod points;
/// Check shield and chassis anchors for a nearby ground via.
pub use points::chassis_stitching_readiness;
/// Preserve the grid-taking entry point for native chassis center comparisons.
pub use points::chassis_stitching_readiness_with_grid;
/// Check connector candidates near the edge for same-layer ground.
pub use points::connector_return_path_readiness;
/// Check likely power pad and via centers for local same-layer ground.
pub use points::decoupling_proximity_readiness;
/// Look for another distinct via center on the same power net.
pub use points::power_via_array_readiness;
/// Review high-speed transition vias for nearby ground stitching.
pub use points::return_path_readiness;

/// Stage net and missing diameter annotations from nearby IPC records.
pub use ipc::apply_ipc356_nets;
/// Check IPC point proximity to native copper centers.
pub use ipc::ipc356_coverage;
/// Compare supplied IPC diameters against nearby board drills.
pub use ipc::ipc356_drill_diameter;

use super::intersection_for_check;
use crate::kicad::{BoardModel, CopperFeature, CopperKind};
use crate::projection::NativeProfile;
use crate::report::{Severity, Violation};
use crate::{PcbGeometryUncertainty, PcbRegion, Scalar};

/// Count a positive native envelope once and keep only certified shortfalls.
/// Empty and nonpositive envelopes supply no width. A refused measurement
/// or ordering remains an error for the caller to attribute to this feature.
fn narrow_copper_width(
    feature: &CopperFeature,
    minimum: &Scalar,
    measured_features: &mut usize,
) -> Result<Option<Scalar>, crate::PcbGeometryUncertainty> {
    let Some(width) = minimum_bounding_dimension(&feature.region)? else {
        return Ok(None);
    };
    if crate::scalar::try_compare(&width, &Scalar::zero())?.is_le() {
        return Ok(None);
    }
    *measured_features += 1;
    if crate::scalar::try_compare(&width, minimum)?.is_ge() {
        return Ok(None);
    }
    Ok(Some(width))
}

/// Request a finite report anchor only for a certified shortfall.
fn narrow_copper_witness(
    feature: &CopperFeature,
    minimum: &Scalar,
    measured_features: &mut usize,
) -> Result<Option<(Scalar, [f64; 2])>, crate::PcbGeometryUncertainty> {
    narrow_copper_width(feature, minimum, measured_features)?
        .map(|width| feature.try_location_f64().map(|anchor| (width, anchor)))
        .transpose()
}

/// Report an error when the shorter axis-aligned span of a selected KiCad
/// copper feature is positive and strictly below `minimum_width` in millimeters.
///
/// An empty layer list includes all features. Other names match exactly.
/// Empty envelopes are skipped. A diagonal trace or a feature with a local
/// constriction can have a large envelope despite narrow copper. Verify
/// etch limits and actual conductor widths against the native design rules.
/// A failed bound, comparison or finite anchor projection produces a layer
/// uncertainty and leaves the other features eligible for inspection.
pub fn copper_width_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    minimum_width: &Scalar,
) -> Vec<Violation> {
    let features = selected_copper_features(board, selected_layers);
    let mut measured_features = 0usize;
    let mut violations = Vec::new();

    for feature in &features {
        let Some(Some((width, location))) = crate::checks::geometry_result_for_check(
            narrow_copper_witness(feature, minimum_width, &mut measured_features),
            "copper-width-readiness",
            &[&feature.layer],
            &mut violations,
        ) else {
            continue;
        };

        violations.push(Violation::new(
            "copper-width-readiness",
            Severity::Error,
            vec![feature.layer.clone()],
            None,
            Vec::new(),
            vec![location],
            Some(format!(
                "parsed {:?} copper width {width:.6} is below minimum {minimum_width:.6}",
                feature.kind
            )),
        ));
    }

    log::trace!(
        "copper-width readiness: source={} selected_features={} measured_features={} selected_layers={} minimum_width={minimum_width:.6} violations={}",
        board.source,
        features.len(),
        measured_features,
        selected_layers.len(),
        violations.len()
    );

    violations
}

/// Warn when parsed KiCad copper has no assigned net.
///
/// IPC-D-356B exists to exchange bare-board electrical test intent; after KiCad
/// parsing and any IPC-D-356 annotation pass, remaining unnetted copper is
/// suspect for intentional shields, mechanical copper, parser misses, or true
/// release-data gaps. This check only reports the ambiguity so a reviewer can
/// confirm the source board and test handoff.
pub fn copper_net_intent(board: &BoardModel, selected_layers: &[String]) -> Vec<Violation> {
    crate::checks::run_geometry_check("copper-net-intent", &[&board.source], || {
        let features = selected_copper_features(board, selected_layers);
        let mut violations = Vec::new();

        for feature in &features {
            if feature.net.is_some() {
                continue;
            }
            violations.push(Violation::new(
                "copper-net-intent",
                Severity::Warning,
                vec![feature.layer.clone()],
                None,
                Vec::new(),
                vec![feature.try_location_f64()?],
                Some(format!(
                    "parsed {:?} copper has no net after KiCad parsing and IPC-D-356 annotation",
                    feature.kind
                )),
            ));
        }

        log::trace!(
            "copper-net intent: source={} selected_features={} selected_layers={} violations={}",
            board.source,
            features.len(),
            selected_layers.len(),
            violations.len()
        );

        Ok(violations)
    })
}

/// Warn for each non-plated board hole whose actual overlap with a
/// selected copper zone contains a component strictly above `min_area`.
/// Center inclusion alone cannot certify the disk area. Tangency has
/// no regularized area. Geometry and marker failures retain attribution
/// without replacing findings for other pairs.
pub fn plane_clearance_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    min_area: &Scalar,
) -> Vec<Violation> {
    let drills = board
        .drills
        .iter()
        .filter(|d| !d.plated)
        .collect::<Vec<_>>();
    let zones = selected_copper_features(board, selected_layers)
        .into_iter()
        .filter(|feature| feature.kind == CopperKind::Zone)
        .collect::<Vec<_>>();
    DiskReview::Plane.review(board, &drills, &zones, &Scalar::zero(), min_area)
}

/// Validate an inferred net or pair before accepting it. For a warning,
/// require all source markers in the given order. A local failure replaces
/// only that warning and identifies the failing layer. The enclosing board
/// review owns the shared work and STRICT receipt.
fn report_feature_group<'a>(
    features: impl IntoIterator<Item = &'a CopperFeature>,
    layers: BTreeSet<&str>,
    check: &str,
    message: Option<String>,
    findings: &mut Vec<Violation>,
) {
    let features = features.into_iter();
    let mut locations = if message.is_some() {
        Vec::with_capacity(features.size_hint().0)
    } else {
        Vec::new()
    };
    for feature in features {
        let result = if message.is_some() {
            feature
                .try_location_f64()
                .map(|location| locations.push(location))
        } else {
            feature.region.ensure_exact_geometry(check)
        };
        if super::geometry_result_for_check(result, check, &[&feature.layer], findings).is_none() {
            return;
        }
    }
    if let Some(message) = message {
        findings.push(Violation::new(
            check,
            Severity::Warning,
            layers.into_iter().map(str::to_owned).collect(),
            None,
            Vec::new(),
            locations,
            Some(message),
        ));
    }
}

/// Warn when a selected feature with a power-like net name has a positive
/// shorter envelope span below `minimum_power_width` in millimeters.
///
/// Net matching uses case-insensitive ASCII substrings such as `VBUS`.
/// The layer filter, axis-aligned proxy and per-feature uncertainty follow
/// [`copper_width_readiness`]. This screen can miss local constrictions.
/// Current capacity also depends on stackup, copper weight and temperature rise.
pub fn high_current_neck_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    minimum_power_width: &Scalar,
) -> Vec<Violation> {
    let features = selected_copper_features(board, selected_layers);
    let mut high_current_features = 0usize;
    let mut measured_features = 0usize;
    let mut violations = Vec::new();

    for feature in &features {
        let Some(net) = feature.net.as_deref() else {
            continue;
        };
        if !looks_high_current_net(net) {
            continue;
        }
        high_current_features += 1;

        let Some(Some((width, location))) = crate::checks::geometry_result_for_check(
            narrow_copper_witness(feature, minimum_power_width, &mut measured_features),
            "high-current-neck-readiness",
            &[&feature.layer],
            &mut violations,
        ) else {
            continue;
        };

        violations.push(Violation::new(
            "high-current-neck-readiness",
            Severity::Warning,
            vec![feature.layer.clone()],
            None,
            Vec::new(),
            vec![location],
            Some(format!(
                "likely high-current net {net} has {:?} copper neck width {width:.6} below preferred power width {minimum_power_width:.6}",
                feature.kind
            )),
        ));
    }

    log::trace!(
        "high-current neck readiness: source={} selected_features={} high_current_features={} measured_features={} selected_layers={} minimum_power_width={minimum_power_width:.6} violations={}",
        board.source,
        features.len(),
        high_current_features,
        measured_features,
        selected_layers.len(),
        violations.len()
    );

    violations
}

/// Match high-speed protocol or clock hints anywhere in the ASCII-folded name.
pub(super) fn looks_high_speed_net(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    let tokens = [
        "USB", "D+", "D-", "DP", "DM", "CLK", "CLOCK", "TX", "RX", "SERDES", "PCIE", "PCI", "MIPI",
        "LVDS", "HDMI", "ETH", "RGMII", "SGMII", "SATA", "CAN",
    ];

    tokens.iter().any(|token| normalized.contains(token))
}

/// Match ASCII power hints anywhere in the net name, including inside longer labels.
pub(super) fn looks_high_current_net(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    let tokens = [
        "VBAT", "VBUS", "VIN", "VCC", "VDD", "VOUT", "PWR", "POWER", "MOTOR", "PHASE", "+12V",
        "+5V", "+3V3", "12V", "5V", "3V3", "1V8",
    ];

    tokens.iter().any(|token| normalized.contains(token))
}

/// Recognize mains, rectifier and voltage fragments for high-voltage review.
pub(super) fn looks_high_voltage_net(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    let tokens = [
        "HV", "HIGHV", "MAINS", "LINE", "NEUTRAL", "LIVE", "VAC", "AC_L", "AC_N", "RECT", "BULK",
        "400V", "240V", "230V", "120V", "48V",
    ];

    tokens.iter().any(|token| normalized.contains(token))
}

/// Recognize RF feeds and radio or antenna hints by ASCII substring.
pub(super) fn looks_rf_or_antenna_net(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    let tokens = [
        "RF", "ANT", "ANTENNA", "GNSS", "GPS", "WIFI", "BT_", "BLE", "LTE",
    ];

    tokens.iter().any(|token| normalized.contains(token))
}

/// Recognize chassis, shield and protective earth aliases or suffixes.
pub(super) fn looks_chassis_net(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    matches!(
        normalized.as_str(),
        "CHASSIS" | "SHIELD" | "EARTH" | "PE" | "PROTECTIVE_EARTH"
    ) || normalized.ends_with("_SHIELD")
        || normalized.ends_with("-SHIELD")
        || normalized.contains("CHASSIS")
}

/// Recognize common ground names or a separator followed by GND, ignoring ASCII case.
pub(super) fn looks_ground_net(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    matches!(
        normalized.as_str(),
        "GND" | "GROUND" | "PGND" | "AGND" | "DGND"
    ) || normalized.ends_with("_GND")
        || normalized.ends_with("-GND")
}

/// Match edge or gold-contact hints as case-insensitive ASCII substrings.
pub(super) fn looks_gold_finger_net(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    let tokens = ["GOLD", "FINGER", "EDGE", "CARD_EDGE", "CONN_EDGE"];

    tokens.iter().any(|token| normalized.contains(token))
}

/// Recognize connector, shield or bus-power fragments without inferring a package.
pub(super) fn looks_connector_net(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    let tokens = [
        "CONN",
        "CONNECTOR",
        "USB",
        "JACK",
        "SOCKET",
        "PLUG",
        "HEADER",
        "VBUS",
        "SHIELD",
        "CHASSIS",
        "CARD_EDGE",
        "EDGE_CONN",
    ];

    tokens.iter().any(|token| normalized.contains(token))
}

/// Include connector, fast signal and RF names in exposed-interface review.
pub(super) fn looks_connector_edge_rate_net(net: &str) -> bool {
    looks_connector_net(net) || looks_high_speed_net(net) || looks_rf_or_antenna_net(net)
}

/// Exempt names suggesting either plated edge contacts or chassis bonding from pullback review.
fn looks_edge_intent_net(net: &str) -> bool {
    looks_gold_finger_net(net) || looks_chassis_net(net)
}

/// Select connected material strictly above the native area threshold.
/// Retain the validated components while a second decision determines
/// whether a finite report will be needed.
fn components_above<'a>(
    region: &'a PcbRegion,
    layer: &str,
    minimum: &Scalar,
) -> Result<Vec<NativeProfile<'a>>, PcbGeometryUncertainty> {
    let mut parts = Vec::new();
    for component in region.exact_component_regions()? {
        let profile = NativeProfile::Component(component);
        if crate::scalar::try_compare(&profile.area(layer)?, minimum)?.is_gt() {
            parts.push(profile);
        }
    }
    Ok(parts)
}

/// Draw selected components in order without measuring them again.
/// A failed ring prevents publication of an incomplete shape list.
fn report_components(
    parts: Vec<NativeProfile<'_>>,
    layer: &str,
) -> Result<Vec<crate::report::ViolationPolygon>, PcbGeometryUncertainty> {
    let mut shapes = Vec::new();
    for part in parts {
        for polygon in &part.report(layer)?.0 {
            shapes.push(crate::geometry::finite_shape(polygon)?);
        }
    }
    Ok(shapes)
}

/// Collect all qualifying components of one regularized board operation.
/// Decide strict native area before projecting each component. A failure
/// invalidates this pair's entire shape list.
pub(super) fn component_shapes_above(
    components: &[std::sync::Arc<hypercurve::CurveRegion2>],
    layer: &str,
    min_area: &Scalar,
) -> Result<Vec<crate::report::ViolationPolygon>, crate::PcbGeometryUncertainty> {
    let mut shapes = Vec::new();
    for component in components {
        let profile = crate::projection::NativeProfile::Component(component);
        shapes.extend(profile.shapes_above(layer, min_area)?);
    }
    Ok(shapes)
}

/// Test scheduled copper for a filled intersection or a closed boundary
/// gap. Keep either failure attributed to the left layer and calling rule.
pub(super) fn copper_contact(
    left: &PcbRegion,
    right: &PcbRegion,
    layer: &str,
    tolerance: &Scalar,
    requested_check: &str,
) -> Result<bool, Box<Violation>> {
    let overlap = intersection_for_check(left, right, requested_check, vec![layer.to_owned()])?;
    Ok(
        !crate::checks::is_empty_for_check(&overlap, requested_check, vec![layer.to_owned()])?
            || crate::checks::distance::region_boundaries_within(left, right, tolerance).map_err(
                |uncertainty| {
                    Box::new(crate::checks::geometry_uncertainty_violation(
                        requested_check,
                        vec![layer.to_owned()],
                        uncertainty,
                    ))
                },
            )?,
    )
}

/// Borrow matching features once in board order. An empty filter includes all
/// layers and repeated names do not duplicate a feature.
pub(super) fn selected_copper_features<'a>(
    board: &'a BoardModel,
    selected_layers: &[String],
) -> Vec<&'a CopperFeature> {
    board
        .copper
        .iter()
        .filter(|feature| selected_layers.is_empty() || selected_layers.contains(&feature.layer))
        .collect()
}

/// Summarize counts by layer name and copper kind for CLI display.
/// Sort by layer then kind and separate entries with a comma and space.
/// Names appear verbatim, including embedded commas. No copper yields
/// an empty string.
pub fn layer_names_csv(board: &BoardModel) -> String {
    let mut counts = HashMap::new();
    for feature in &board.copper {
        *counts
            .entry((feature.layer.clone(), feature.kind))
            .or_insert(0usize) += 1;
    }

    let mut layers = counts.into_iter().collect::<Vec<_>>();
    layers.sort_by(|left, right| left.0.cmp(&right.0));
    layers
        .into_iter()
        .map(|((layer, kind), count)| format!("{layer}:{}({count})", kind.as_str()))
        .collect::<Vec<_>>()
        .join(", ")
}

impl CopperKind {
    /// Lowercase source-role label for the board layer summary.
    fn as_str(self) -> &'static str {
        match self {
            CopperKind::Pad => "pad",
            CopperKind::Via => "via",
            CopperKind::Segment => "segment",
            CopperKind::Zone => "zone",
            CopperKind::Artwork => "artwork",
        }
    }
}

/// Board and cross-check fixtures for copper, drills, outlines and process intent.
#[cfg(test)]
mod tests {
    use std::time::Instant;

    use crate::geometry::{Coord, LineString, Polygon};

    use crate::geometry::{
        SourceGridFacts, SourceUnit, circle_polygon, line_polygon, polygons_to_profile,
    };
    use crate::kicad::{BoardModel, CopperFeature, CopperKind, DrillFeature};
    use crate::{LayerMetadata, PcbRegion, PcbRegionExt};

    use crate::checks::{
        annular_ring, annular_ring_tolerance, board_outline_drill_clearance,
        castellation_hole_readiness, castellation_intent, component_edge_clearance_readiness,
        component_hole_clearance_readiness, connector_rework_clearance_readiness,
        dense_pad_escape_readiness, drill_aspect_ratio, drill_spacing, drill_table_consistency,
        drill_to_copper_clearance, drills_to_region, esd_protection_readiness, fiducial_readiness,
        high_voltage_edge_readiness, hot_component_spacing_readiness, local_fiducial_readiness,
        mouse_bite_readiness, plating_intent, rf_keepout_readiness, rf_via_fence_readiness,
        routed_slot_readiness, sensitive_net_spacing_readiness, sensitive_return_readiness,
        switch_node_keepout_readiness, testpoint_accessibility_readiness,
        testpoint_coverage_readiness, thermal_copper_area_readiness,
        thermal_mechanical_keepout_readiness, thermal_pad_via_readiness, thermal_relief_readiness,
        thermal_via_readiness, tooling_hole_readiness, voltage_clearance_readiness,
    };
    use crate::ipc356::{Ipc356AccessSide, Ipc356FeatureType, Ipc356Point, Ipc356Soldermask};

    use super::{
        apply_ipc356_nets, board_edge_exposure, board_edge_exposure_with_grid,
        chassis_stitching_readiness, chassis_stitching_readiness_with_grid,
        connector_return_path_readiness, controlled_impedance_readiness, copper_net_intent,
        copper_width_readiness, decoupling_proximity_readiness, differential_pair_readiness,
        differential_pair_return_readiness, differential_pair_spacing_readiness,
        differential_pair_via_symmetry_readiness, edge_copper_pullback_readiness,
        edge_copper_pullback_readiness_with_grid, edge_stitching_readiness,
        edge_stitching_readiness_with_grid, gold_finger_drill_keepout_readiness,
        gold_finger_edge_readiness, gold_finger_readiness, gold_finger_spacing_readiness,
        high_current_neck_readiness, high_current_readiness, high_speed_edge_readiness,
        high_speed_edge_readiness_with_grid, ipc356_coverage, ipc356_drill_diameter, net_spacing,
        orphaned_zone_readiness, panelization_clearance, plane_clearance_readiness,
        power_plane_readiness, power_via_array_readiness, reference_plane_readiness,
        reference_plane_void_readiness, registration_tolerance, return_path_readiness,
        same_net_island_readiness, teardrop_readiness, trace_junction_acid_trap_readiness,
        via_in_pad_readiness,
    };

    /// A 0.7 mm bore in a pad of roughly 0.4 mm radius falls short of a 0.1 mm ring.
    #[test]
    fn annular_ring_flags_small_pad() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: vec![CopperFeature {
                layer: "F.Cu".to_string(),
                net: Some("GND".to_string()),
                kind: CopperKind::Pad,
                location: [crate::Scalar::zero(), crate::Scalar::zero()],
                region: polygons_to_profile(
                    vec![circle_polygon([0.0, 0.0], 0.4, 32)],
                    Some(LayerMetadata {
                        name: "pad".to_string(),
                    }),
                ),
            }],
            drills: vec![DrillFeature {
                location: [
                    crate::geometry::exact_real(0.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.7"),
                net: Some("GND".to_string()),
                plated: true,
            }],
            board_outline: None,
            panel_features: None,
        };

        assert_eq!(
            annular_ring(&board, &crate::scalar::scalar("0.1"), &[]).len(),
            1
        );
    }

    /// A 0.5 mm radius around a 0.6 mm bore leaves exactly 0.2 mm, including at the cutoff.
    #[test]
    fn annular_ring_allows_via_at_minimum_ring() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: vec![CopperFeature {
                layer: "F.Cu".to_string(),
                net: Some("GND".to_string()),
                kind: CopperKind::Via,
                location: [crate::Scalar::zero(), crate::Scalar::zero()],
                region: polygons_to_profile(
                    vec![circle_polygon([0.0, 0.0], 0.5, 64)],
                    Some(LayerMetadata {
                        name: "via".to_string(),
                    }),
                ),
            }],
            drills: vec![DrillFeature {
                location: [
                    crate::geometry::exact_real(0.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.6"),
                net: Some("GND".to_string()),
                plated: true,
            }],
            board_outline: None,
            panel_features: None,
        };

        assert!(annular_ring(&board, &crate::scalar::scalar("0.1"), &[]).is_empty());
        assert!(annular_ring(&board, &crate::scalar::scalar("0.2"), &[]).is_empty());
        let above = crate::scalar::scalar("0.200000000000000000001");
        let rows = annular_ring(&board, &above, &[]);
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].check, "annular-ring-readiness");
        assert_eq!(rows[0].severity, crate::Severity::Error);
        assert_eq!(rows[0].layers, ["F.Cu"]);
    }

    /// A 0.15 mm nominal ring passes 0.14 mm but loses 0.02 mm to registration.
    #[test]
    fn annular_ring_tolerance_reports_nominal_pass_worst_case_failure() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: vec![copper_disc("GND", CopperKind::Via, [0.0, 0.0], 0.5)],
            drills: vec![DrillFeature {
                location: [
                    crate::geometry::exact_real(0.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.7"),
                net: Some("GND".to_string()),
                plated: true,
            }],
            board_outline: None,
            panel_features: None,
        };

        let violations = annular_ring_tolerance(
            &board,
            &crate::scalar::scalar("0.14"),
            &crate::scalar::scalar("0.02"),
            &[],
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "annular-ring-tolerance");
    }

    /// Exclude both a sufficient worst-case margin and a ring already failing nominally.
    #[test]
    fn annular_ring_tolerance_allows_compliant_or_already_nominal_failures() {
        let compliant = BoardModel {
            source: "test".to_string(),
            copper: vec![copper_disc("GND", CopperKind::Via, [0.0, 0.0], 0.5)],
            drills: vec![DrillFeature {
                location: [
                    crate::geometry::exact_real(0.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.7"),
                net: Some("GND".to_string()),
                plated: true,
            }],
            board_outline: None,
            panel_features: None,
        };
        let nominal_failure = BoardModel {
            source: "test".to_string(),
            copper: vec![copper_disc("GND", CopperKind::Via, [0.0, 0.0], 0.4)],
            drills: vec![DrillFeature {
                location: [
                    crate::geometry::exact_real(0.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.7"),
                net: Some("GND".to_string()),
                plated: true,
            }],
            board_outline: None,
            panel_features: None,
        };

        assert!(
            annular_ring_tolerance(
                &compliant,
                &crate::scalar::scalar("0.12"),
                &crate::scalar::scalar("0.02"),
                &[]
            )
            .is_empty()
        );
        assert!(
            annular_ring_tolerance(
                &nominal_failure,
                &crate::scalar::scalar("0.14"),
                &crate::scalar::scalar("0.02"),
                &[]
            )
            .is_empty()
        );
    }

    /// Only selecting the back via exposes its registration shortfall.
    #[test]
    fn annular_ring_tolerance_respects_selected_layers() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: vec![copper_disc_on_layer(
                "GND",
                CopperKind::Via,
                "B.Cu",
                [0.0, 0.0],
                0.5,
            )],
            drills: vec![DrillFeature {
                location: [
                    crate::geometry::exact_real(0.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.7"),
                net: Some("GND".to_string()),
                plated: true,
            }],
            board_outline: None,
            panel_features: None,
        };

        assert!(
            annular_ring_tolerance(
                &board,
                &crate::scalar::scalar("0.14"),
                &crate::scalar::scalar("0.02"),
                &["F.Cu".to_string()]
            )
            .is_empty()
        );
        assert_eq!(
            annular_ring_tolerance(
                &board,
                &crate::scalar::scalar("0.14"),
                &crate::scalar::scalar("0.02"),
                &["B.Cu".to_string()]
            )
            .len(),
            1
        );
    }

    /// A pad centered on a non-plated hole calls for plating review.
    #[test]
    fn plating_intent_reports_npth_with_nearby_copper() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: vec![copper_disc("GND", CopperKind::Pad, [0.0, 0.0], 0.4)],
            drills: vec![DrillFeature {
                location: [
                    crate::geometry::exact_real(0.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.6"),
                net: None,
                plated: false,
            }],
            board_outline: None,
            panel_features: None,
        };

        let violations = plating_intent(&board, &[], &crate::scalar::scalar("0.05"));

        assert_eq!(violations.len(), 1);
        assert!(
            violations[0]
                .message
                .as_deref()
                .unwrap()
                .contains("non-plated")
        );
    }

    /// A same-net segment cannot serve as the missing land of a plated drill.
    #[test]
    fn plating_intent_reports_plated_drill_without_pad_or_via_copper() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: vec![copper_line(
                "GND",
                CopperKind::Segment,
                [0.0, 0.0],
                [1.0, 0.0],
                0.1,
            )],
            drills: vec![DrillFeature {
                location: [
                    crate::geometry::exact_real(0.5),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.3"),
                net: Some("GND".to_string()),
                plated: true,
            }],
            board_outline: None,
            panel_features: None,
        };

        let violations = plating_intent(&board, &[], &crate::scalar::scalar("0.05"));

        assert_eq!(violations.len(), 1);
        assert!(
            violations[0]
                .message
                .as_deref()
                .unwrap()
                .contains("plated drill")
        );
    }

    /// Accept a ground pad whose anchor is 0.01 mm from its plated drill.
    #[test]
    fn plating_intent_allows_plated_drill_with_same_net_pad() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: vec![copper_disc("GND", CopperKind::Pad, [0.0, 0.0], 0.4)],
            drills: vec![DrillFeature {
                location: [
                    crate::geometry::exact_real(0.01),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.3"),
                net: Some("GND".to_string()),
                plated: true,
            }],
            board_outline: None,
            panel_features: None,
        };

        assert!(plating_intent(&board, &[], &crate::scalar::scalar("0.05")).is_empty());
    }

    /// Keep the non-plated warning and the plated match amid 2,000 remote pads within the time limit.
    #[test]
    fn plating_intent_culls_sparse_copper_fields() {
        let mut copper = (0..2_000)
            .map(|index| {
                copper_disc(
                    &format!("SIG{index}"),
                    CopperKind::Pad,
                    [100.0 + index as f64 * 2.0, 100.0],
                    0.4,
                )
            })
            .collect::<Vec<_>>();
        copper.push(copper_disc("GND", CopperKind::Pad, [0.01, 0.0], 0.4));
        copper.push(copper_disc("SIG_NEAR", CopperKind::Pad, [0.0, 2.0], 0.4));
        let board = BoardModel {
            source: "test".to_string(),
            copper,
            drills: vec![
                DrillFeature {
                    location: [
                        crate::geometry::exact_real(0.0),
                        crate::geometry::exact_real(0.0),
                    ],
                    diameter: crate::scalar::scalar("0.3"),
                    net: Some("GND".to_string()),
                    plated: true,
                },
                DrillFeature {
                    location: [
                        crate::geometry::exact_real(0.0),
                        crate::geometry::exact_real(2.0),
                    ],
                    diameter: crate::scalar::scalar("0.6"),
                    net: None,
                    plated: false,
                },
            ],
            board_outline: None,
            panel_features: None,
        };

        let started = std::time::Instant::now();
        let violations = plating_intent(&board, &[], &crate::scalar::scalar("0.05"));

        assert_eq!(violations.len(), 1);
        assert!(
            violations[0]
                .message
                .as_deref()
                .unwrap()
                .contains("non-plated")
        );
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "plating intent should cull sparse copper fields before exact center checks"
        );
    }

    /// Mark the 0.18 mm non-plated drill at its center for a 0.25 mm route minimum.
    #[test]
    fn routed_slot_readiness_reports_small_npth_mechanical_drills() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: Vec::new(),
            drills: vec![DrillFeature {
                location: [
                    crate::geometry::exact_real(1.0),
                    crate::geometry::exact_real(2.0),
                ],
                diameter: crate::scalar::scalar("0.18"),
                net: None,
                plated: false,
            }],
            board_outline: None,
            panel_features: None,
        };

        let violations = routed_slot_readiness(&board, &crate::scalar::scalar("0.25"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "routed-slot-readiness");
        assert_eq!(violations[0].locations, vec![[1.0, 2.0]]);
    }

    /// Exclude the plated, zero-diameter and above-minimum records from cutter review.
    #[test]
    fn routed_slot_readiness_allows_plated_zero_or_large_drills() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: Vec::new(),
            drills: vec![
                DrillFeature {
                    location: [
                        crate::geometry::exact_real(0.0),
                        crate::geometry::exact_real(0.0),
                    ],
                    diameter: crate::scalar::scalar("0.18"),
                    net: Some("GND".to_string()),
                    plated: true,
                },
                DrillFeature {
                    location: [
                        crate::geometry::exact_real(1.0),
                        crate::geometry::exact_real(0.0),
                    ],
                    diameter: crate::scalar::scalar("0.0"),
                    net: None,
                    plated: false,
                },
                DrillFeature {
                    location: [
                        crate::geometry::exact_real(2.0),
                        crate::geometry::exact_real(0.0),
                    ],
                    diameter: crate::scalar::scalar("0.35"),
                    net: None,
                    plated: false,
                },
            ],
            board_outline: None,
            panel_features: None,
        };

        assert!(routed_slot_readiness(&board, &crate::scalar::scalar("0.25")).is_empty());
    }

    /// Only the 0.15 mm hole exceeds a 10 to 1 limit through 1.6 mm of board.
    #[test]
    fn drill_aspect_ratio_flags_small_holes_for_board_thickness() {
        let drills = vec![
            DrillFeature {
                location: [
                    crate::geometry::exact_real(0.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.15"),
                net: None,
                plated: true,
            },
            DrillFeature {
                location: [
                    crate::geometry::exact_real(1.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.4"),
                net: None,
                plated: true,
            },
        ];

        let violations = drill_aspect_ratio(
            "drills",
            &drills,
            &crate::scalar::scalar("1.6"),
            &crate::scalar::scalar("10.0"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].locations, vec![[0.0, 0.0]]);
    }

    /// A zero bore calls for the dedicated undefined-ratio warning.
    #[test]
    fn drill_aspect_ratio_reports_zero_diameter_without_dividing() {
        let drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.0),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.0"),
            net: None,
            plated: true,
        }];

        let violations = drill_aspect_ratio(
            "drills",
            &drills,
            &crate::scalar::scalar("1.6"),
            &crate::scalar::scalar("10.0"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            violations[0]
                .message
                .as_deref()
                .unwrap()
                .contains("undefined")
        );
    }

    /// Match nearby board and Excellon centers before flagging their 0.15 mm diameter difference.
    #[test]
    fn drill_table_consistency_reports_kicad_excellon_diameter_conflicts() {
        let board_drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.0),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.30"),
            net: Some("GND".to_string()),
            plated: true,
        }];
        let excellon_drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.01),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.45"),
            net: None,
            plated: true,
        }];

        let violations = drill_table_consistency(
            &board_drills,
            &excellon_drills,
            &[],
            &crate::scalar::scalar("0.05"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "drill-table-consistency");
    }

    /// Attribute the diameter conflict to the Excellon and IPC-D-356 sources in that order.
    #[test]
    fn drill_table_consistency_reports_excellon_ipc356_diameter_conflicts() {
        let excellon_drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(1.0),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.30"),
            net: None,
            plated: true,
        }];
        let points = vec![Ipc356Point {
            net: "GND".to_string(),
            reference: Some("V1".to_string()),
            pin: None,
            location: [
                crate::geometry::exact_real(1.01),
                crate::geometry::exact_real(0.0),
            ],
            diameter: Some(crate::scalar::scalar("0.50")),
            access_side: None,
            feature_type: None,
            soldermask: None,
        }];

        let violations = drill_table_consistency(
            &[],
            &excellon_drills,
            &points,
            &crate::scalar::scalar("0.05"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(
            violations[0].layers,
            vec![
                "Excellon drills".to_string(),
                "IPC-D-356 drills".to_string()
            ]
        );
    }

    /// Accept a small diameter difference and ignore the larger remote hole.
    #[test]
    fn drill_table_consistency_allows_matching_or_unmatched_records() {
        let board_drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.0),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.30"),
            net: Some("GND".to_string()),
            plated: true,
        }];
        let excellon_drills = vec![
            DrillFeature {
                location: [
                    crate::geometry::exact_real(0.01),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.31"),
                net: None,
                plated: true,
            },
            DrillFeature {
                location: [
                    crate::geometry::exact_real(10.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.90"),
                net: None,
                plated: true,
            },
        ];

        assert!(
            drill_table_consistency(
                &board_drills,
                &excellon_drills,
                &[],
                &crate::scalar::scalar("0.05")
            )
            .is_empty()
        );
    }

    /// A mathematically equal but unresolved limit must block both strict and preview callers.
    #[test]
    fn copper_width_readiness_requires_a_certified_order() {
        use crate::Scalar;
        let board = board_with_copper(vec![copper_rect(
            "VBUS",
            CopperKind::Pad,
            "F.Cu",
            0.,
            0.,
            1.,
            2.,
        )]);
        let limit = Scalar::one() + crate::test_support::terminal_zero(Scalar::zero());
        assert_eq!(crate::scalar::compare(&Scalar::one(), &limit), None);
        let verify = || {
            for (check, run) in [
                (
                    crate::Check::HighCurrentNeckReadiness,
                    high_current_neck_readiness
                        as fn(&BoardModel, &[String], &Scalar) -> Vec<crate::Violation>,
                ),
                (crate::Check::CopperWidthReadiness, copper_width_readiness),
            ] {
                let mut findings = Vec::new();
                let coverage = crate::ReadinessRunner::new([check])
                    .run(&mut findings, |_, sink| {
                        sink.extend(run(&board, &[], &limit));
                        Ok::<_, std::convert::Infallible>(crate::CheckRunDisposition::Executed)
                    })
                    .unwrap();
                assert_eq!(
                    coverage.checks[0].status,
                    crate::CheckExecutionStatus::Uncertain
                );
                assert_eq!(coverage.blocking_count(), 1);
                assert_eq!(findings.len(), 1);
                assert_eq!(findings[0].check, "geometry-uncertainty");
                assert_eq!(findings[0].layers, ["F.Cu"]);
                assert!(
                    findings[0]
                        .message
                        .as_ref()
                        .unwrap()
                        .contains("scalar-comparison")
                );
                assert!(run(&board, &[], &Scalar::one()).is_empty());
            }
        };
        verify();
        hypercurve::CurvePreviewOptions::try_approximate_512(1.0, 1.0)
            .unwrap()
            .evaluate(verify);
    }

    /// A failed anchor projection keeps earlier and later narrow features in input order.
    #[test]
    fn copper_width_readiness_preserves_neighboring_evidence() {
        let mut middle = copper_rect("VBUS", CopperKind::Pad, "B.Cu", 2., 0., 3., 2.);
        middle.location[0] = crate::scalar::scalar("1e400");
        let board = board_with_copper(vec![
            copper_rect("VBUS", CopperKind::Pad, "F.Cu", 0., 0., 1., 2.),
            middle,
            copper_rect("VBUS", CopperKind::Pad, "F.Cu", 4., 0., 5., 2.),
        ]);
        for (name, findings) in [
            (
                "high-current-neck-readiness",
                high_current_neck_readiness(&board, &[], &2.into()),
            ),
            (
                "copper-width-readiness",
                copper_width_readiness(&board, &[], &2.into()),
            ),
        ] {
            assert_eq!(findings.len(), 3);
            assert_eq!(findings[0].check, name);
            assert_eq!(findings[0].locations, [[0.5, 1.]]);
            assert_eq!(findings[1].check, "geometry-uncertainty");
            assert_eq!(findings[1].layers, ["B.Cu"]);
            assert_eq!(findings[2].check, name);
            assert_eq!(findings[2].locations, [[4.5, 1.]]);
        }
    }

    /// A horizontal 0.08 mm stroke falls below the 0.12 mm envelope threshold.
    #[test]
    fn copper_width_readiness_reports_narrow_kicad_feature() {
        let board = board_with_copper(vec![copper_line(
            "SIG",
            CopperKind::Segment,
            [0.0, 0.0],
            [1.0, 0.0],
            0.08,
        )]);

        let violations = copper_width_readiness(&board, &[], &crate::scalar::scalar("0.12"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "copper-width-readiness");
    }

    /// Skip an empty zone and accept a stroke above the width limit.
    #[test]
    fn copper_width_readiness_allows_wide_or_degenerate_features() {
        let mut degenerate = copper_disc("SIG", CopperKind::Zone, [2.0, 0.0], 0.0);
        degenerate.region = polygons_to_profile(Vec::new(), None);
        let board = board_with_copper(vec![
            copper_line("SIG", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.16),
            degenerate,
        ]);

        assert!(copper_width_readiness(&board, &[], &crate::scalar::scalar("0.12")).is_empty());
    }

    /// A front-only filter excludes a narrow back trace that a back-only filter catches.
    #[test]
    fn copper_width_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![copper_line_on_layer(
            "SIG",
            CopperKind::Segment,
            "B.Cu",
            [0.0, 0.0],
            [1.0, 0.0],
            0.08,
        )]);

        assert!(
            copper_width_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.12")
            )
            .is_empty()
        );
        assert_eq!(
            copper_width_readiness(
                &board,
                &["B.Cu".to_string()],
                &crate::scalar::scalar("0.12")
            )
            .len(),
            1
        );
    }

    /// Check that 2,000 separated compliant traces finish within the local two-second gate.
    #[test]
    fn copper_width_readiness_handles_large_sparse_feature_sets() {
        let copper = (0..2_000)
            .map(|index| {
                let x = index as f64 * 2.0;
                copper_line("SIG", CopperKind::Segment, [x, 0.0], [x + 1.0, 0.0], 0.16)
            })
            .collect::<Vec<_>>();
        let board = board_with_copper(copper);

        let started = std::time::Instant::now();
        let violations = copper_width_readiness(&board, &[], &crate::scalar::scalar("0.12"));

        assert!(violations.is_empty());
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "copper width readiness should stay linear over sparse feature sets"
        );
    }

    /// Report the unassigned zone at its anchor while the neighboring ground pad keeps its
    /// net.
    #[test]
    fn copper_net_intent_reports_unnetted_kicad_copper() {
        let mut unnetted = copper_disc("GND", CopperKind::Zone, [0.0, 0.0], 0.5);
        unnetted.net = None;
        let board = board_with_copper(vec![
            copper_disc("GND", CopperKind::Pad, [1.0, 0.0], 0.5),
            unnetted,
        ]);

        let violations = copper_net_intent(&board, &[]);

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "copper-net-intent");
        assert_eq!(violations[0].locations, vec![[0.0, 0.0]]);
    }

    /// Select back copper from two unassigned zones and require the sole warning to name that
    /// layer.
    #[test]
    fn copper_net_intent_respects_selected_layers() {
        let mut unnetted_front =
            copper_disc_on_layer("GND", CopperKind::Zone, "F.Cu", [0.0, 0.0], 0.5);
        unnetted_front.net = None;
        let mut unnetted_back =
            copper_disc_on_layer("GND", CopperKind::Zone, "B.Cu", [1.0, 0.0], 0.5);
        unnetted_back.net = None;
        let board = board_with_copper(vec![unnetted_front, unnetted_back]);

        let violations = copper_net_intent(&board, &["B.Cu".to_string()]);

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].layers, vec!["B.Cu".to_string()]);
    }

    /// Find one unassigned pad among 2,000 named segments within the two-second fixture limit.
    #[test]
    fn copper_net_intent_handles_large_sparse_feature_sets() {
        let mut copper = (0..2_000)
            .map(|index| {
                let x = index as f64 * 2.0;
                copper_line("SIG", CopperKind::Segment, [x, 0.0], [x + 1.0, 0.0], 0.16)
            })
            .collect::<Vec<_>>();
        copper.push(unnetted_copper_disc_on_layer("F.Cu", [0.0, 2.0], 0.20));
        let board = board_with_copper(copper);

        let started = std::time::Instant::now();
        let violations = copper_net_intent(&board, &[]);

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "copper net-intent readiness should stay linear over sparse feature sets"
        );
    }

    /// Build three isolated unit-gap pairs. Move each right member to
    /// back copper for registration review, retaining the same coordinates.
    fn clearance_pairs(cross_layer: bool) -> BoardModel {
        let layer = if cross_layer { "B.Cu" } else { "F.Cu" };
        board_with_copper(
            [0., 10., 20.]
                .into_iter()
                .flat_map(|x| {
                    [
                        copper_rect("A", CopperKind::Pad, "F.Cu", x, 0., x + 1., 1.),
                        copper_rect("B", CopperKind::Pad, layer, x + 2., 0., x + 3., 1.),
                    ]
                })
                .collect(),
        )
    }

    /// Exercise the same separation contract on one layer or across two layers.
    fn review_clearance(
        board: &BoardModel,
        cross_layer: bool,
        limit: &crate::Scalar,
        area: &crate::Scalar,
    ) -> Vec<crate::Violation> {
        if cross_layer {
            registration_tolerance(board, limit, area)
        } else {
            net_spacing(board, limit, &[], area)
        }
    }

    /// The gap and area comparisons must be decided even inside a preview.
    #[test]
    fn board_clearance_requires_decided_limit_and_area() {
        let limit =
            crate::Scalar::one() + crate::test_support::terminal_zero(crate::Scalar::zero());
        assert_eq!(crate::scalar::compare(&crate::Scalar::one(), &limit), None);
        let verify = || {
            for cross in [false, true] {
                let mut board = clearance_pairs(cross);
                board.copper.truncate(2);
                let gap = review_clearance(&board, cross, &limit, &0.into());
                board.copper[1].region = board.copper[0].region.clone();
                let area = review_clearance(&board, cross, &0.into(), &limit);
                for rows in [gap, area] {
                    assert_eq!(rows.len(), 1, "{rows:?}");
                    assert_eq!(rows[0].check, "geometry-uncertainty");
                    assert!(rows[0].locations.is_empty() && rows[0].polygons.is_empty());
                }
            }
        };
        verify();
        hypercurve::CurvePreviewOptions::try_approximate_512(1., 1.)
            .unwrap()
            .evaluate(verify);
    }

    /// An island inside a hole is separated by the gap to its inner ring.
    /// Retain exact limits on either side of binary64 range and resolution.
    #[test]
    fn board_clearance_respects_holes_and_exact_limits() {
        for cross in [false, true] {
            let mut board = clearance_pairs(cross);
            board.copper.truncate(2);
            board.copper[0].region = region(vec![Polygon::new(
                square(0., -2., 5., 3.).exterior().clone(),
                vec![reversed_square(1., -1., 4., 2.).exterior().clone()],
            )]);
            let hits =
                |value| review_clearance(&board, cross, &crate::scalar::scalar(value), &0.into());
            assert!(hits("0.999999999999999999999").is_empty());
            for limit in ["1", "1e400"] {
                let rows = hits(limit);
                assert_eq!(rows.len(), 1, "{rows:?}");
                assert!(rows[0].polygons.is_empty());
                assert_eq!(rows[0].locations.len(), 2);
            }
            board.copper[0].region = region(Vec::new());
            assert!(
                review_clearance(&board, cross, &crate::scalar::scalar("1e400"), &0.into())
                    .is_empty()
            );
        }
    }

    /// A negative limit disables marker fallback but preserves area reports.
    /// Unrepresentable rings only block pairs that actually need a polygon.
    #[test]
    fn board_clearance_projects_only_required_geometry() {
        for cross in [false, true] {
            let mut board = clearance_pairs(cross);
            board.copper.truncate(2);
            board.copper[1].region = board.copper[0].region.clone();
            assert!(review_clearance(&board, cross, &(-1).into(), &1.into()).is_empty());
            let rows = review_clearance(&board, cross, &(-1).into(), &0.into());
            assert_eq!(rows.len(), 1);
            assert_eq!(rows[0].polygons.len(), 1);

            let remote = crate::geometry::rectangle_region(
                &[crate::scalar::scalar("1e400"), 0.into()],
                &[1.into(), 1.into()],
                &0.into(),
            )
            .unwrap();
            for feature in &mut board.copper {
                feature.region = PcbRegion::new(remote.clone(), None);
            }
            let rows = review_clearance(&board, cross, &0.into(), &0.into());
            assert_eq!(rows.len(), 1, "{rows:?}");
            assert_eq!(rows[0].check, "geometry-uncertainty");
            let rows = review_clearance(&board, cross, &0.into(), &1.into());
            assert_eq!(rows.len(), 1, "{rows:?}");
            assert_eq!(rows[0].locations.len(), 2);
            assert!(rows[0].polygons.is_empty());
        }
    }

    /// Exhaustion suppresses all three warm reports. A new budget restores
    /// the same ordered findings, including the panel's single source marker.
    #[test]
    fn board_clearance_denial_and_retry() {
        let mut front = clearance_pairs(false);
        front.panel_features = Some(region(vec![square(-2., 0., -1., 1.)]));
        let back = clearance_pairs(true);
        let review = || {
            [
                net_spacing(&front, &1.into(), &[], &0.into()),
                registration_tolerance(&back, &1.into(), &0.into()),
                panelization_clearance(&front, &[], &1.into(), &0.into()),
            ]
        };
        let expected = review();
        assert_eq!(expected.each_ref().map(Vec::len), [3, 3, 1]);
        for (rows, count) in expected.iter().zip([2, 2, 1]) {
            assert!(rows.iter().all(|row| row.locations.len() == count));
        }
        let denied = hypercurve::evaluate_with_budget(
            crate::PREDICATE_POLICY,
            hypercurve::WorkBudget::ZERO,
            || {
                crate::test_support::deny_refinement();
                for rows in review() {
                    assert_eq!(rows.len(), 1, "{rows:?}");
                    assert_eq!(rows[0].check, "geometry-uncertainty");
                    assert!(rows[0].message.as_ref().unwrap().contains("budget"));
                }
            },
        );
        assert!(denied.result.is_err());
        assert_eq!(
            serde_json::to_value(review()).unwrap(),
            serde_json::to_value(expected).unwrap()
        );
    }

    /// One failed projection cannot replace the neighboring pair results.
    /// Registration markers follow layer order, unlike same-layer board order.
    #[test]
    fn board_clearance_preserves_independent_pairs() {
        for cross in [false, true] {
            let mut board = clearance_pairs(cross);
            board.copper[3].location[0] = crate::scalar::scalar("1e400");
            let rows = review_clearance(&board, cross, &1.into(), &0.into());
            assert_eq!(rows.len(), 3, "{rows:?}");
            let (check, severity, layers) = if cross {
                (
                    "layer-registration-tolerance",
                    crate::Severity::Warning,
                    vec!["B.Cu", "F.Cu"],
                )
            } else {
                (
                    "different-net-spacing",
                    crate::Severity::Error,
                    vec!["F.Cu"],
                )
            };
            assert_eq!(rows[1].check, "geometry-uncertainty");
            assert_eq!(rows[1].layers, layers);
            assert!(rows[1].locations.is_empty());
            for (i, x) in [(0, 0.), (2, 20.)] {
                let mut locations = [[x + 0.5, 0.5], [x + 2.5, 0.5]];
                if cross {
                    locations.reverse();
                }
                assert_eq!(rows[i].check, check);
                assert_eq!(rows[i].severity, severity);
                assert_eq!(rows[i].layers, layers);
                assert_eq!(rows[i].locations, locations);
            }
        }
    }

    /// A strictly contained pad has zero material separation even though
    /// its boundary is one unit from the enclosing copper. The strict area
    /// gate chooses between polygon and anchor evidence at equality.
    #[test]
    fn board_clearance_keeps_filtered_containment() {
        for cross in [false, true] {
            let mut board = board_with_copper(vec![
                copper_rect("A", CopperKind::Zone, "F.Cu", 0., 0., 4., 4.),
                copper_rect(
                    "B",
                    CopperKind::Pad,
                    if cross { "B.Cu" } else { "F.Cu" },
                    1.,
                    1.,
                    2.,
                    2.,
                ),
            ]);
            let rows = review_clearance(&board, cross, &0.into(), &1.into());
            assert_eq!(rows.len(), 1, "{rows:?}");
            assert!(rows[0].polygons.is_empty());
            let mut locations = [[2., 2.], [1.5, 1.5]];
            if cross {
                locations.reverse();
            }
            assert_eq!(rows[0].locations, locations);
            board.copper[0].location[0] = crate::scalar::scalar("1e400");
            let rows = review_clearance(&board, cross, &0.into(), &0.into());
            assert_eq!(rows.len(), 1);
            assert!(rows[0].locations.is_empty());
            assert_eq!(rows[0].polygons.len(), 1);
            assert_eq!(rows[0].polygons[0].area, 1.);
        }
    }

    /// A candidate inside the expanded box but more than one unit
    /// away diagonally does not contribute a layer to a panel finding.
    #[test]
    fn panelization_clearance_reports_only_hit_layers() {
        let mut board = board_with_copper(vec![
            copper_rect("A", CopperKind::Pad, "F.Cu", 2., 0., 3., 1.),
            copper_rect("B", CopperKind::Pad, "B.Cu", 1.75, 1.75, 2.75, 2.75),
        ]);
        board.panel_features = Some(region(vec![square(0., 0., 1., 1.)]));
        let rows = panelization_clearance(&board, &[], &1.into(), &0.into());
        assert_eq!(rows.len(), 1, "{rows:?}");
        assert_eq!(rows[0].check, "panelization-clearance");
        assert_eq!(rows[0].layers, ["F.Cu"]);
        assert_eq!(rows[0].locations, [[2.5, 0.5]]);
    }

    /// A pad inside a panel feature remains a hit at the area cutoff.
    /// Only its copper anchor is required for the marker.
    #[test]
    fn panelization_clearance_keeps_filtered_containment() {
        let mut board = board_with_copper(vec![copper_rect(
            "A",
            CopperKind::Pad,
            "F.Cu",
            1.,
            1.,
            2.,
            2.,
        )]);
        board.panel_features = Some(region(vec![square(0., 0., 4., 4.)]));
        let rows = panelization_clearance(&board, &[], &0.into(), &1.into());
        assert_eq!(rows.len(), 1, "{rows:?}");
        assert_eq!(rows[0].check, "panelization-clearance");
        assert!(rows[0].polygons.is_empty());
        assert_eq!(rows[0].locations, [[1.5, 1.5]]);
    }

    /// Do not require a binary64 drawing of a remote exact panel blocker
    /// just to prove that it cannot affect the board.
    #[test]
    fn panelization_clearance_needs_no_remote_drawing() {
        let mut board = board_with_copper(vec![copper_rect(
            "A",
            CopperKind::Pad,
            "F.Cu",
            0.,
            0.,
            1.,
            1.,
        )]);
        let remote = crate::geometry::rectangle_region(
            &[crate::scalar::scalar("1e400"), 0.into()],
            &[1.into(), 1.into()],
            &0.into(),
        )
        .unwrap();
        board.panel_features = Some(PcbRegion::new(remote, None));
        assert!(
            board
                .panel_features
                .as_ref()
                .unwrap()
                .try_to_multipolygon()
                .is_err()
        );
        let rows = panelization_clearance(&board, &[], &1.into(), &0.into());
        assert!(rows.is_empty(), "{rows:?}");
    }

    /// Refusing one hole union must not erase the separate artwork
    /// and non-plated hole groups, even on the same copper layer.
    #[test]
    fn panelization_clearance_keeps_independent_sources() {
        let mut board = board_with_copper(vec![copper_rect(
            "A",
            CopperKind::Pad,
            "F.Cu",
            0.,
            0.,
            1.,
            1.,
        )]);
        board.panel_features = Some(region(vec![square(-2., 0., -1., 1.)]));
        let mut hole = DrillFeature {
            location: [3.into(), 0.into()],
            diameter: 2.into(),
            net: None,
            plated: false,
        };
        board.drills.push(hole.clone());
        hole.diameter = (-1).into();
        let rows = panelization_clearance(&board, &[hole], &1.into(), &0.into());
        assert_eq!(rows.len(), 3, "{rows:?}");
        assert_eq!(rows[1].check, "geometry-uncertainty");
        assert_eq!(rows[1].layers, ["Excellon panel drills"]);
        for i in [0, 2] {
            assert_eq!(rows[i].check, "panelization-clearance");
            assert_eq!(rows[i].locations, [[0.5, 0.5]]);
        }
    }

    /// No panel report may borrow the missing anchor of another feature.
    /// Keep proved hits in the group with a separate blocking diagnostic.
    #[test]
    fn panelization_clearance_keeps_other_markers() {
        let mut board = board_with_copper(vec![
            copper_rect("A", CopperKind::Pad, "F.Cu", 2., 0., 3., 1.),
            copper_rect("B", CopperKind::Pad, "B.Cu", -2., 0., -1., 1.),
        ]);
        board.copper[0].location[0] = crate::scalar::scalar("1e400");
        board.panel_features = Some(region(vec![square(0., 0., 1., 1.)]));
        let rows = panelization_clearance(&board, &[], &1.into(), &0.into());
        assert_eq!(rows.len(), 2, "{rows:?}");
        assert_eq!(rows[0].check, "geometry-uncertainty");
        assert_eq!(rows[0].layers, ["F.Cu"]);
        assert_eq!(rows[1].check, "panelization-clearance");
        assert_eq!(rows[1].layers, ["B.Cu"]);
        assert_eq!(rows[1].locations, [[-1.5, 0.5]]);
    }

    /// Include a named-to-unassigned unit gap once at equality in either
    /// order. The named anchor comes first even when its source comes last.
    #[test]
    fn net_spacing_checks_unnamed_neighbors_in_both_orders() {
        let named = copper_rect("P", CopperKind::Segment, "F.Cu", 0., 0., 1., 1.);
        let mut other = copper_rect("P", CopperKind::Segment, "F.Cu", 2., 0., 3., 1.);
        let review = |board: &BoardModel| net_spacing(board, &1.into(), &[], &0.into());
        let mut board = board_with_copper(vec![named, other.clone()]);
        assert!(review(&board).is_empty());
        other.net = None;
        board.copper[1] = other;
        for _ in 0..2 {
            let findings = review(&board);
            assert_eq!(findings.len(), 1);
            assert_eq!(findings[0].check, "different-net-spacing");
            assert_eq!(findings[0].severity, crate::Severity::Error);
            assert_eq!(findings[0].locations, [[0.5, 0.5], [2.5, 0.5]]);
            assert!(net_spacing(&board, &0.into(), &[], &0.into()).is_empty());
            assert!(net_spacing(&board, &1.into(), &["B.Cu".into()], &0.into()).is_empty());
            board.copper.reverse();
        }
        board.copper[0].net = None;
        assert!(review(&board).is_empty());
    }

    /// Report the overlap between two differently named front-layer pads.
    #[test]
    fn net_spacing_flags_close_different_nets() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: vec![feature("A", [0.0, 0.0]), feature("B", [0.9, 0.0])],
            drills: Vec::new(),
            board_outline: None,
            panel_features: None,
        };

        assert_eq!(
            net_spacing(
                &board,
                &crate::scalar::scalar("0.2"),
                &[],
                &crate::scalar::scalar("1.0e-9"),
            )
            .len(),
            1
        );
    }

    /// Flag the two adjacent gaps along a pad and two vias at 0.28 mm pitch.
    #[test]
    fn net_spacing_covers_pad_via_and_via_spacing() {
        let selected_layers = vec!["F.Cu".to_string()];
        let pad = copper_disc("PAD", CopperKind::Pad, [0.0, 0.0], 0.12);
        let via_a = copper_disc("VIA_A", CopperKind::Via, [0.28, 0.0], 0.12);
        let via_b = copper_disc("VIA_B", CopperKind::Via, [0.56, 0.0], 0.12);
        let board = BoardModel {
            source: "test".to_string(),
            copper: vec![pad, via_a, via_b],
            drills: Vec::new(),
            board_outline: None,
            panel_features: None,
        };

        let violations = net_spacing(
            &board,
            &crate::scalar::scalar("0.20"),
            &selected_layers,
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 2);
    }

    /// Retain a single overlapping pair in the timed sparse pad review.
    #[test]
    fn net_spacing_culls_large_sparse_feature_sets() {
        let mut copper = Vec::new();
        for index in 0..600 {
            copper.push(feature(
                &format!("N{index}"),
                [(index % 30) as f64 * 5.0, (index / 30) as f64 * 5.0],
            ));
        }
        copper.push(feature("NEAR", [0.6, 0.0]));
        let board = board_with_copper(copper);

        let start = std::time::Instant::now();
        let violations = net_spacing(
            &board,
            &crate::scalar::scalar("0.2"),
            &[],
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            start.elapsed() < std::time::Duration::from_secs(2),
            "large sparse net-spacing check should stay in the broad phase"
        );
    }

    /// Report a ground via wholly within its ground pad.
    #[test]
    fn via_in_pad_readiness_reports_same_net_overlap() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: vec![
                copper_disc("GND", CopperKind::Pad, [0.0, 0.0], 0.30),
                copper_disc("GND", CopperKind::Via, [0.05, 0.0], 0.12),
            ],
            drills: Vec::new(),
            board_outline: None,
            panel_features: None,
        };

        let violations = via_in_pad_readiness(&board, &[], &crate::scalar::scalar("1.0e-9"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "via-in-pad-readiness");
    }

    /// Ignore a distant ground via and a coincident signal via at a ground pad.
    #[test]
    fn via_in_pad_readiness_allows_distant_or_different_net_vias() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: vec![
                copper_disc("GND", CopperKind::Pad, [0.0, 0.0], 0.30),
                copper_disc("GND", CopperKind::Via, [1.0, 0.0], 0.12),
                copper_disc("SIG", CopperKind::Via, [0.0, 0.0], 0.12),
            ],
            drills: Vec::new(),
            board_outline: None,
            panel_features: None,
        };

        assert!(via_in_pad_readiness(&board, &[], &crate::scalar::scalar("1.0e-9")).is_empty());
    }

    /// Review the back copper overlap only when that layer is selected.
    #[test]
    fn via_in_pad_readiness_respects_selected_layers() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: vec![
                copper_disc_on_layer("GND", CopperKind::Pad, "B.Cu", [0.0, 0.0], 0.30),
                copper_disc_on_layer("GND", CopperKind::Via, "B.Cu", [0.0, 0.0], 0.12),
            ],
            drills: Vec::new(),
            board_outline: None,
            panel_features: None,
        };

        assert!(
            via_in_pad_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
        assert_eq!(
            via_in_pad_readiness(
                &board,
                &["B.Cu".to_string()],
                &crate::scalar::scalar("1.0e-9")
            )
            .len(),
            1
        );
    }

    /// Keep the one same-net overlap within the time limit amid 2,000 remote pads.
    #[test]
    fn via_in_pad_readiness_culls_sparse_pad_fields() {
        let mut copper = (0..2_000)
            .map(|index| {
                copper_disc(
                    &format!("GND_{index}"),
                    CopperKind::Pad,
                    [100.0 + index as f64 * 4.0, 100.0],
                    0.30,
                )
            })
            .collect::<Vec<_>>();
        copper.push(copper_disc("GND", CopperKind::Pad, [0.0, 0.0], 0.30));
        copper.push(copper_disc("GND", CopperKind::Via, [0.05, 0.0], 0.12));
        let board = board_with_copper(copper);

        let started = std::time::Instant::now();
        let violations = via_in_pad_readiness(&board, &[], &crate::scalar::scalar("1.0e-9"));

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "via-in-pad should spatially cull distant pads before exact overlap review"
        );
    }

    /// Turn the unit overlap into a via on a pad or a segment on a via.
    /// Keep separate anchors to check source order in each report.
    fn land_pair(via: bool) -> BoardModel {
        let mut board = teardrop_board();
        if via {
            board.copper[0].kind = CopperKind::Via;
            board.copper[1].kind = CopperKind::Pad;
        }
        board
    }

    /// Run both land screens on the same unit-width, unit-area fixtures.
    fn land_findings(board: &BoardModel, via: bool, area: &crate::Scalar) -> Vec<crate::Violation> {
        if via {
            via_in_pad_readiness(board, &[], area)
        } else {
            teardrop_readiness(board, &[], &2.into(), area)
        }
    }

    /// A failed anchor projection or construction belongs to just one
    /// via/pad pair. Preserve the surrounding ordered findings and evidence.
    #[test]
    fn via_in_pad_readiness_keeps_other_pads() {
        for invalid_region in [false, true] {
            let mut board = land_pair(true);
            let mut failed = board.copper[1].clone();
            if invalid_region {
                failed.region = failed.region.with_exact_construction_error("invalid pad");
            } else {
                failed.location[0] = crate::scalar::scalar("1e400");
            }
            board.copper.push(failed);
            board
                .copper
                .push(copper_rect("SIG", CopperKind::Pad, "F.Cu", 2., 0., 3., 1.));
            let rows = via_in_pad_readiness(&board, &[], &0.into());
            assert_eq!(rows.len(), 3, "{rows:?}");
            assert_eq!(rows[1].check, "geometry-uncertainty");
            assert_eq!(rows[1].layers, ["F.Cu"]);
            let detail = rows[1].message.as_deref().unwrap();
            assert!(detail.contains("via-in-pad-readiness"));
            assert!(detail.contains(if invalid_region {
                "invalid pad"
            } else {
                "copper-feature-location"
            }));
            for i in [0, 2] {
                assert_eq!(rows[i].check, "via-in-pad-readiness");
                assert_eq!(rows[i].severity, crate::Severity::Warning);
                assert_eq!(rows[i].layers, ["F.Cu"]);
                assert_eq!(rows[i].locations, [[1.5, 0.5], [i as f64 + 0.5, 0.5]]);
                assert_eq!(rows[i].polygons.len(), 1);
                assert_eq!(rows[i].polygons[0].area, 1.);
            }
        }
    }

    /// A remote unit square has no finite drawing. Its exact area still
    /// decides equality before either a report ring or marker is needed.
    #[test]
    fn land_contact_checks_area_before_projection() {
        let x = crate::scalar::scalar("1e400");
        let remote = crate::geometry::rectangle_region(
            &[x.clone(), 0.into()],
            &[1.into(), 1.into()],
            &0.into(),
        )
        .unwrap();
        for via in [true, false] {
            let mut board = land_pair(via);
            for feature in &mut board.copper {
                feature.region = PcbRegion::new(remote.clone(), None);
                feature.location[0] = x.clone();
            }
            assert!(board.copper[0].region.try_to_multipolygon().is_err());
            let rows = land_findings(&board, via, &1.into());
            assert!(rows.is_empty(), "{via} {rows:?}");
            let rows = land_findings(&board, via, &0.into());
            assert_eq!(rows.len(), 1, "{rows:?}");
            assert_eq!(rows[0].check, "geometry-uncertainty");
            assert_eq!(rows[0].layers, ["F.Cu"]);
            assert!(rows[0].locations.is_empty() && rows[0].polygons.is_empty());
        }
    }

    /// Even with no matching net, shared work denial blocks publication.
    /// Retry the same board after leaving the exhausted scope.
    #[test]
    fn land_contact_denial_and_retry() {
        for via in [true, false] {
            let mut board = land_pair(via);
            board.copper[1].net = None;
            let review = || land_findings(&board, via, &0.into());
            assert!(review().is_empty());
            let denied = hypercurve::evaluate_with_budget(
                crate::PREDICATE_POLICY,
                hypercurve::WorkBudget::ZERO,
                || {
                    crate::test_support::deny_refinement();
                    let rows = review();
                    assert_eq!(rows.len(), 1, "{via} {rows:?}");
                    assert_eq!(rows[0].check, "geometry-uncertainty");
                    assert_eq!(rows[0].layers, ["test"]);
                    assert!(rows[0].message.as_ref().unwrap().contains("budget"));
                },
            );
            assert!(denied.result.is_err());
            assert!(review().is_empty());
        }
    }

    /// Detached markers do not control geometry. Measure disconnected
    /// components individually, even when their sum exceeds the cutoff.
    #[test]
    fn land_contact_filters_components_independently() {
        for via in [true, false] {
            let mut board = land_pair(via);
            board.copper[0].location = [100.into(), 0.into()];
            board.copper[1].location = [(-100).into(), 0.into()];
            board.copper[1].region = region(vec![square(0., 0., 1., 1.), square(2., 0., 2.5, 1.)]);
            assert!(land_findings(&board, via, &1.into()).is_empty());
            let rows = land_findings(&board, via, &crate::scalar::scalar("0.5"));
            assert_eq!(rows.len(), 1);
            assert_eq!(rows[0].locations, [[100., 0.], [-100., 0.]]);
            assert_eq!(rows[0].polygons.len(), 1);
            assert_eq!(rows[0].polygons[0].area, 1.);
            let rows = land_findings(&board, via, &0.into());
            assert_eq!(rows.len(), 1);
            let mut areas = rows[0].polygons.iter().map(|p| p.area).collect::<Vec<_>>();
            areas.sort_by(f64::total_cmp);
            assert_eq!(areas, [0.5, 1.]);
        }
    }

    /// Filling only a hole or sharing an edge creates no regularized
    /// overlap, even with a negative cutoff and an unusable marker.
    #[test]
    fn land_contact_requires_material() {
        for via in [true, false] {
            let mut board = land_pair(via);
            board.copper[1].location[0] = crate::scalar::scalar("1e400");
            let frame = Polygon::new(
                square(-1., -1., 4., 2.).exterior().clone(),
                vec![reversed_square(0., 0., 3., 1.).exterior().clone()],
            );
            for boundary in [frame, square(3., 0., 4., 1.)] {
                board.copper[1].region = region(vec![boundary]);
                assert!(land_findings(&board, via, &(-1).into()).is_empty());
            }
        }
    }

    /// A possible equality still needs a strict area decision under preview.
    /// A missing net makes the pair ineligible before that comparison.
    #[test]
    fn land_contact_requires_decided_area_for_eligible_pairs() {
        let limit =
            crate::Scalar::one() + crate::test_support::terminal_zero(crate::Scalar::zero());
        assert_eq!(crate::scalar::compare(&crate::Scalar::one(), &limit), None);
        let verify = || {
            for via in [true, false] {
                let mut board = land_pair(via);
                let rows = land_findings(&board, via, &limit);
                assert_eq!(rows.len(), 1, "{rows:?}");
                assert_eq!(rows[0].check, "geometry-uncertainty");
                assert_eq!(rows[0].layers, ["F.Cu"]);
                board.copper[0].net = None;
                board.copper[1].net = None;
                assert!(land_findings(&board, via, &limit).is_empty());
            }
        };
        verify();
        hypercurve::CurvePreviewOptions::try_approximate_512(1., 1.)
            .unwrap()
            .evaluate(verify);
    }

    /// Pair a unit-width strip with an anchor covering one square millimeter.
    fn teardrop_board() -> BoardModel {
        board_with_copper(vec![
            copper_rect("SIG", CopperKind::Segment, "F.Cu", 0., 0., 3., 1.),
            copper_rect("SIG", CopperKind::Via, "F.Cu", 0., 0., 1., 1.),
        ])
    }

    /// Both the strict shortfall and the strictly positive excess area need proofs.
    #[test]
    fn teardrop_readiness_requires_width_and_area_evidence() {
        use crate::Scalar;
        let board = teardrop_board();
        let limit = Scalar::one() + crate::test_support::terminal_zero(Scalar::zero());
        let verify = || {
            for findings in [
                teardrop_readiness(&board, &[], &limit, &0.into()),
                teardrop_readiness(&board, &[], &2.into(), &limit),
            ] {
                assert_eq!(findings.len(), 1);
                assert_eq!(findings[0].check, "geometry-uncertainty");
                assert_eq!(findings[0].layers, ["F.Cu"]);
            }
            assert!(teardrop_readiness(&board, &[], &1.into(), &0.into()).is_empty());
            assert!(teardrop_readiness(&board, &[], &2.into(), &1.into()).is_empty());
            let findings = teardrop_readiness(&board, &[], &2.into(), &0.into());
            assert_eq!(findings.len(), 1);
            assert_eq!(findings[0].check, "teardrop-readiness");
            assert_eq!(findings[0].polygons[0].area, 1.);
        };
        verify();
        hypercurve::CurvePreviewOptions::try_approximate_512(1., 1.)
            .unwrap()
            .evaluate(verify);
    }

    /// Report each same-net overlap independently even when one witness fails.
    #[test]
    fn teardrop_readiness_preserves_other_anchors() {
        for invalid_region in [false, true] {
            let mut board = teardrop_board();
            let mut failed = board.copper[1].clone();
            if invalid_region {
                failed.region = failed.region.with_exact_construction_error("bad anchor");
            } else {
                failed.location[0] = crate::scalar::scalar("1e400");
            }
            board.copper.push(failed);
            board
                .copper
                .push(copper_rect("SIG", CopperKind::Pad, "F.Cu", 2., 0., 3., 1.));
            let findings = teardrop_readiness(&board, &[], &2.into(), &0.into());
            assert_eq!(findings.len(), 3);
            assert_eq!(findings[0].locations, [[1.5, 0.5], [0.5, 0.5]]);
            assert_eq!(findings[1].check, "geometry-uncertainty");
            assert_eq!(findings[1].layers, ["F.Cu"]);
            let message = findings[1].message.as_deref().unwrap();
            assert!(message.contains("teardrop-readiness"));
            if invalid_region {
                assert!(message.contains("profile-intersection"));
                assert!(message.contains("bad anchor"));
            } else {
                assert!(message.contains("copper-feature-location"));
            }
            assert_eq!(findings[2].locations, [[1.5, 0.5], [2.5, 0.5]]);
        }
    }

    /// A segment without any same-layer, same-net land needs no width decision.
    #[test]
    fn teardrop_readiness_ignores_unrelated_anchors() {
        use crate::Scalar;
        let mut board = teardrop_board();
        let limit = Scalar::one() + crate::test_support::terminal_zero(Scalar::zero());
        board.copper[1].net = Some("OTHER".into());
        assert!(teardrop_readiness(&board, &[], &limit, &0.into()).is_empty());
        board.copper[1].net = Some("SIG".into());
        board.copper[1].layer = "B.Cu".into();
        assert!(teardrop_readiness(&board, &[], &limit, &0.into()).is_empty());
        board.copper[1].layer = "F.Cu".into();
        board.copper[0].net = None;
        assert!(teardrop_readiness(&board, &[], &limit, &0.into()).is_empty());
    }

    /// A narrow stroke entering a circular land needs review.
    #[test]
    fn teardrop_readiness_reports_narrow_segment_into_pad() {
        let board = board_with_copper(vec![
            copper_disc("SIG", CopperKind::Pad, [0.0, 0.0], 0.25),
            copper_line("SIG", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.08),
        ]);

        let violations = teardrop_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.12"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "teardrop-readiness");
    }

    /// Ignore wide strokes and narrow strokes on a different net.
    #[test]
    fn teardrop_readiness_allows_wide_or_different_net_segment_entries() {
        let board = board_with_copper(vec![
            copper_disc("SIG", CopperKind::Pad, [0.0, 0.0], 0.25),
            copper_line("SIG", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.16),
            copper_line("OTHER", CopperKind::Segment, [0.0, 0.0], [0.0, 1.0], 0.08),
        ]);

        assert!(
            teardrop_readiness(
                &board,
                &[],
                &crate::scalar::scalar("0.12"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
    }

    /// Both segment and land must belong to a selected layer.
    #[test]
    fn teardrop_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![
            copper_disc_on_layer("SIG", CopperKind::Pad, "B.Cu", [0.0, 0.0], 0.25),
            copper_line_on_layer(
                "SIG",
                CopperKind::Segment,
                "B.Cu",
                [0.0, 0.0],
                [1.0, 0.0],
                0.08,
            ),
        ]);

        assert!(
            teardrop_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.12"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
        assert_eq!(
            teardrop_readiness(
                &board,
                &["B.Cu".to_string()],
                &crate::scalar::scalar("0.12"),
                &crate::scalar::scalar("1.0e-9")
            )
            .len(),
            1
        );
    }

    /// Schedule one nearby overlap among two thousand remote circular lands.
    #[test]
    fn teardrop_readiness_culls_sparse_anchor_fields() {
        let mut copper = (0..2_000)
            .map(|index| {
                copper_disc(
                    &format!("SIG_{index}"),
                    CopperKind::Pad,
                    [100.0 + index as f64 * 4.0, 100.0],
                    0.25,
                )
            })
            .collect::<Vec<_>>();
        copper.push(copper_disc("SIG", CopperKind::Pad, [0.0, 0.0], 0.25));
        copper.push(copper_line(
            "SIG",
            CopperKind::Segment,
            [0.0, 0.0],
            [1.0, 0.0],
            0.08,
        ));
        let board = board_with_copper(copper);

        let started = std::time::Instant::now();
        let violations = teardrop_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.12"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "teardrop review should spatially cull distant anchors before exact overlap review"
        );
    }

    /// Flag the ground pad fully embedded in the surrounding ground zone for thermal relief
    /// review.
    #[test]
    fn thermal_relief_readiness_reports_pad_embedded_in_same_net_zone() {
        let board = board_with_copper(vec![
            copper_disc("GND", CopperKind::Pad, [0.0, 0.0], 0.20),
            copper_rect("GND", CopperKind::Zone, "F.Cu", -1.0, -1.0, 1.0, 1.0),
        ]);

        let violations = thermal_relief_readiness(&board, &[], &crate::scalar::scalar("1.0e-9"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "thermal-relief-readiness");
    }

    /// Exercise both exclusions together with an overlapping signal zone and a distant ground
    /// zone.
    #[test]
    fn thermal_relief_readiness_allows_distant_or_different_net_zones() {
        let board = board_with_copper(vec![
            copper_disc("GND", CopperKind::Pad, [0.0, 0.0], 0.20),
            copper_rect("SIG", CopperKind::Zone, "F.Cu", -1.0, -1.0, 1.0, 1.0),
            copper_rect("GND", CopperKind::Zone, "F.Cu", 2.0, 2.0, 3.0, 3.0),
        ]);

        assert!(thermal_relief_readiness(&board, &[], &crate::scalar::scalar("1.0e-9")).is_empty());
    }

    /// Report the ground via inside its zone only when back copper is selected.
    #[test]
    fn thermal_relief_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![
            copper_disc_on_layer("GND", CopperKind::Via, "B.Cu", [0.0, 0.0], 0.20),
            copper_rect("GND", CopperKind::Zone, "B.Cu", -1.0, -1.0, 1.0, 1.0),
        ]);

        assert!(
            thermal_relief_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
        assert_eq!(
            thermal_relief_readiness(
                &board,
                &["B.Cu".to_string()],
                &crate::scalar::scalar("1.0e-9")
            )
            .len(),
            1
        );
    }

    /// Require a plane clearance warning for a nonplated bore centered in a ground zone.
    #[test]
    fn plane_clearance_readiness_reports_npth_intersecting_zone() {
        let mut board = board_with_copper(vec![copper_rect(
            "GND",
            CopperKind::Zone,
            "F.Cu",
            -1.0,
            -1.0,
            1.0,
            1.0,
        )]);
        board.drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.0),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.5"),
            net: None,
            plated: false,
        }];

        let violations = plane_clearance_readiness(&board, &[], &crate::scalar::scalar("1.0e-9"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "plane-clearance-readiness");
    }

    /// Allow a plated ground drill through the plane and a nonplated drill outside it.
    #[test]
    fn plane_clearance_readiness_allows_plated_or_distant_holes() {
        let mut board = board_with_copper(vec![copper_rect(
            "GND",
            CopperKind::Zone,
            "F.Cu",
            -1.0,
            -1.0,
            1.0,
            1.0,
        )]);
        board.drills = vec![
            DrillFeature {
                location: [
                    crate::geometry::exact_real(0.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.5"),
                net: Some("GND".to_string()),
                plated: true,
            },
            DrillFeature {
                location: [
                    crate::geometry::exact_real(3.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.5"),
                net: None,
                plated: false,
            },
        ];

        assert!(
            plane_clearance_readiness(&board, &[], &crate::scalar::scalar("1.0e-9")).is_empty()
        );
    }

    /// Only the back layer selection exposes the plane intersecting the nonplated hole.
    #[test]
    fn plane_clearance_readiness_respects_selected_layers() {
        let mut board = board_with_copper(vec![copper_rect(
            "GND",
            CopperKind::Zone,
            "B.Cu",
            -1.0,
            -1.0,
            1.0,
            1.0,
        )]);
        board.drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.0),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.5"),
            net: None,
            plated: false,
        }];

        assert!(
            plane_clearance_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
        assert_eq!(
            plane_clearance_readiness(
                &board,
                &["B.Cu".to_string()],
                &crate::scalar::scalar("1.0e-9")
            )
            .len(),
            1
        );
    }

    /// Screen 2,000 zones against 400 distant holes within two seconds without reporting a
    /// collision.
    #[test]
    fn plane_clearance_readiness_culls_sparse_zone_and_drill_fields() {
        let mut board = board_with_copper(
            (0..2_000)
                .map(|index| {
                    let x = 100.0 + index as f64 * 3.0;
                    copper_rect("GND", CopperKind::Zone, "F.Cu", x, 100.0, x + 1.0, 101.0)
                })
                .collect(),
        );
        board.drills = (0..400)
            .map(|index| DrillFeature {
                location: [
                    crate::geometry::exact_real(index as f64 * 3.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.5"),
                net: None,
                plated: false,
            })
            .collect();
        let start = Instant::now();

        let violations = plane_clearance_readiness(&board, &[], &crate::scalar::scalar("1.0e-9"));

        assert!(violations.is_empty());
        assert!(
            start.elapsed().as_secs_f64() < 2.0,
            "plane clearance should index sparse zone/drill fields"
        );
    }

    /// Three disjoint copper boxes cross the lower edge. Vary anchors
    /// independently so both finite warnings bracket the local failure.
    fn neighbor_field(net: &str) -> BoardModel {
        let mut board = board_with_outline(square(0., 0., 16., 8.));
        board.copper = [4., 8., 12.]
            .into_iter()
            .map(|x| copper_rect(net, CopperKind::Via, "F.Cu", x - 0.5, -0.5, x + 0.5, 0.5))
            .collect();
        board
    }

    /// Keep both independent warnings, including their source order.
    fn neighbor_warnings(rows: &[crate::Violation], rule: &str) {
        assert_eq!(rows.len(), 3, "{rows:?}");
        assert_eq!(rows[0].check, rule);
        assert_eq!(rows[0].locations, [[4., 0.]]);
        assert_eq!(rows[1].check, "geometry-uncertainty");
        assert!(rows[1].locations.is_empty());
        assert_eq!(rows[2].check, rule);
        assert_eq!(rows[2].locations, [[12., 0.]]);
    }

    /// A failed marker cannot suppress connector and power warnings.
    #[test]
    fn board_neighbors_same_layer_markers() {
        let mut b = neighbor_field("USB_VCC_SHIELD");
        b.copper[1].location[0] = crate::scalar::scalar("1e400");
        neighbor_warnings(
            &connector_return_path_readiness(&b, &[], &1.into(), &1.into()),
            "connector-return-path-readiness",
        );
        neighbor_warnings(
            &decoupling_proximity_readiness(&b, &[], &1.into()),
            "decoupling-proximity-readiness",
        );
    }

    /// Only the center at eight has a ground via at the unresolved limit.
    #[test]
    fn board_neighbors_unknown_stitch() {
        let mut b = neighbor_field("USB_VCC_SHIELD");
        b.copper.push(copper_rect(
            "GND",
            CopperKind::Via,
            "B.Cu",
            8.5,
            -0.5,
            9.5,
            0.5,
        ));
        let radius =
            crate::Scalar::one() + crate::test_support::terminal_zero(crate::Scalar::zero());
        neighbor_warnings(
            &chassis_stitching_readiness(&b, &[], &radius),
            "chassis-stitching-readiness",
        );
        neighbor_warnings(
            &return_path_readiness(&b, &radius, &[]),
            "return-path-readiness",
        );
        neighbor_warnings(
            &edge_stitching_readiness(&b, &[], &1.into(), &radius, &0.into()),
            "edge-stitching-readiness",
        );
    }

    /// A failed same-net marker leaves the two reportable isolated
    /// locations and the separate warnings on both neighboring nets.
    #[test]
    fn board_neighbors_power_marker() {
        let mut b = neighbor_field("VCC_B");
        b.copper[1].location[0] = crate::scalar::scalar("1e400");
        b.copper.extend(neighbor_field("VCC_C").copper);
        b.copper.extend(neighbor_field("VCC_A").copper);
        let rows = power_via_array_readiness(&b, &[], &1.into());
        assert_eq!(rows.len(), 4, "{rows:?}");
        assert_eq!(rows[1].check, "geometry-uncertainty");
        assert_eq!(rows[1].subjects.len(), 1);
        assert_eq!(rows[1].subjects[0].kind, "net");
        assert_eq!(rows[1].subjects[0].id, "VCC_B");
        for (i, net) in [(0, "VCC_A"), (2, "VCC_B"), (3, "VCC_C")] {
            assert_eq!(rows[i].check, "power-via-array-readiness");
            assert!(rows[i].message.as_ref().unwrap().contains(net));
        }
        assert_eq!(rows[0].locations, [[4., 0.], [8., 0.], [12., 0.]]);
        assert_eq!(rows[2].locations, [[4., 0.], [12., 0.]]);
        assert_eq!(rows[3].locations, rows[0].locations);
    }

    /// Two uncertain pitch ties cannot erase the third via's isolation.
    #[test]
    fn board_neighbors_power_uncertain_pair() {
        let mut b = neighbor_field("VCC");
        b.copper[1].location[0] = 5.into();
        let radius =
            crate::Scalar::one() + crate::test_support::terminal_zero(crate::Scalar::zero());
        let rows = power_via_array_readiness(&b, &[], &radius);
        assert_eq!(rows.len(), 2, "{rows:?}");
        assert_eq!(rows[0].check, "geometry-uncertainty");
        assert_eq!(rows[1].check, "power-via-array-readiness");
        assert_eq!(rows[1].locations, [[12., 0.]]);
    }

    /// A failed difference is local to the copper feature being tested.
    #[test]
    fn board_neighbors_edge_difference() {
        let mut b = neighbor_field("USB");
        b.copper[1].region = b.copper[1]
            .region
            .clone()
            .with_exact_construction_error("missing copper");
        neighbor_warnings(
            &board_edge_exposure(&b, &[], &0.into()),
            "board-edge-exposure",
        );
        neighbor_warnings(
            &high_speed_edge_readiness(&b, &[], &1.into(), &0.into()),
            "high-speed-edge-readiness",
        );
        neighbor_warnings(
            &edge_stitching_readiness(&b, &[], &1.into(), &1.into(), &0.into()),
            "edge-stitching-readiness",
        );
        for f in &mut b.copper {
            f.net = Some("SIG".into());
        }
        neighbor_warnings(
            &edge_copper_pullback_readiness(&b, &[], &1.into(), &0.into()),
            "edge-copper-pullback-readiness",
        );
    }

    /// A four-square-millimeter feature outside finite drawing range
    /// needs no drawing at the exact area cutoff, even for a named net.
    #[test]
    fn board_neighbors_remote_area() {
        let mut b = trace_square_pair(crate::scalar::scalar("1e400"));
        b.board_outline = neighbor_field("SIG").board_outline;
        b.copper.truncate(1);
        assert!(board_edge_exposure(&b, &[], &4.into()).is_empty());
        assert!(edge_copper_pullback_readiness(&b, &[], &1.into(), &4.into()).is_empty());
        b.copper[0].net = Some("USB".into());
        assert!(high_speed_edge_readiness(&b, &[], &1.into(), &4.into()).is_empty());
        assert!(edge_stitching_readiness(&b, &[], &1.into(), &1.into(), &4.into()).is_empty());
        let rows = board_edge_exposure(&b, &[], &3.into());
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].check, "geometry-uncertainty");
    }

    /// The voltage screen has the same strict native area requirement.
    #[test]
    fn board_neighbors_voltage_area() {
        let mut b = trace_square_pair(crate::scalar::scalar("1e400"));
        b.board_outline = neighbor_field("SIG").board_outline;
        b.copper.truncate(1);
        b.copper[0].net = Some("HV".into());
        assert!(high_voltage_edge_readiness(&b, &[], &1.into(), &4.into()).is_empty());
    }

    /// A certified stitch on another selected layer clears even a
    /// qualifying intrusion whose anchor and rings cannot be reported.
    #[test]
    fn board_neighbors_stitched_remote() {
        let mut b = trace_square_pair(crate::scalar::scalar("1e400"));
        b.board_outline = neighbor_field("SIG").board_outline;
        b.copper[0].net = Some("USB".into());
        b.copper[1].net = Some("GND".into());
        b.copper[1].kind = CopperKind::Via;
        b.copper[1].layer = "B.Cu".into();
        let run = |layers: &[String]| {
            edge_stitching_readiness(&b, layers, &1.into(), &1.into(), &0.into())
        };
        let rows = run(&[]);
        assert!(rows.is_empty(), "{rows:?}");
        let rows = run(&["F.Cu".into()]);
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].check, "geometry-uncertainty");
    }

    /// The inset boundary has no excess area. Its exact one-unit gap
    /// still triggers each inclusive gap test, even for unassigned copper.
    #[test]
    fn board_neighbors_inset_contact() {
        let mut b = neighbor_field("USB");
        b.copper = vec![copper_rect("USB", CopperKind::Pad, "F.Cu", 4., 1., 5., 2.)];
        let one = crate::Scalar::one();
        let zero = crate::Scalar::zero();
        let marker = |rows: Vec<crate::Violation>, check: &str| {
            assert_eq!(rows.len(), 1, "{rows:?}");
            assert_eq!(rows[0].check, check);
            assert_eq!(rows[0].locations, [[4.5, 1.5]]);
            assert!(rows[0].polygons.is_empty());
        };
        assert!(board_edge_exposure(&b, &[], &zero).is_empty());
        assert!(high_speed_edge_readiness(&b, &[], &one, &zero).is_empty());
        marker(
            edge_stitching_readiness(&b, &[], &one, &one, &zero),
            "edge-stitching-readiness",
        );
        marker(
            connector_return_path_readiness(&b, &[], &one, &one),
            "connector-return-path-readiness",
        );
        b.copper[0].net = Some("HV".into());
        assert!(high_voltage_edge_readiness(&b, &[], &one, &zero).is_empty());
        b.copper[0].net = None;
        marker(
            edge_copper_pullback_readiness(&b, &[], &one, &zero),
            "edge-copper-pullback-readiness",
        );
    }

    /// A back-layer via can stitch a front-layer signal across the
    /// selected stack. A front-layer pad serves only same-layer searches.
    #[test]
    fn board_neighbors_ground_scope() {
        let mut b = neighbor_field("USB_VCC_SHIELD");
        b.copper.truncate(1);
        b.copper.push(copper_rect(
            "GND",
            CopperKind::Via,
            "B.Cu",
            4.5,
            -0.5,
            5.5,
            0.5,
        ));
        let one = crate::Scalar::one();
        let check = |board: &BoardModel, layers: &[String], same_layer: bool, stitch: bool| {
            for (rows, name, covered) in [
                (
                    connector_return_path_readiness(board, layers, &one, &one),
                    "connector-return-path-readiness",
                    same_layer,
                ),
                (
                    decoupling_proximity_readiness(board, layers, &one),
                    "decoupling-proximity-readiness",
                    same_layer,
                ),
                (
                    chassis_stitching_readiness(board, layers, &one),
                    "chassis-stitching-readiness",
                    stitch,
                ),
                (
                    return_path_readiness(board, &one, layers),
                    "return-path-readiness",
                    stitch,
                ),
                (
                    edge_stitching_readiness(board, layers, &one, &one, &0.into()),
                    "edge-stitching-readiness",
                    stitch,
                ),
            ] {
                assert_eq!(rows.len(), usize::from(!covered), "{name} {rows:?}");
                if !covered {
                    assert_eq!(rows[0].check, name);
                    assert_eq!(rows[0].locations, [[4., 0.]]);
                }
            }
        };
        check(&b, &[], false, true);
        check(&b, &["F.Cu".into(), "F.Cu".into()], false, false);
        b.copper[1].kind = CopperKind::Pad;
        check(&b, &[], false, false);
        b.copper[1].layer = "F.Cu".into();
        check(&b, &[], true, false);
    }

    /// Copies at the same center lack a distinct neighbor. A second
    /// center exactly one unit away covers both copies across layers.
    #[test]
    fn board_neighbors_coincident_power() {
        let mut b = neighbor_field("VCC");
        b.copper.truncate(1);
        let mut copy = b.copper[0].clone();
        copy.layer = "B.Cu".into();
        b.copper.push(copy);
        let rows = power_via_array_readiness(&b, &[], &1.into());
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].check, "power-via-array-readiness");
        assert_eq!(rows[0].layers, ["B.Cu", "F.Cu"]);
        assert_eq!(rows[0].locations, [[4., 0.], [4., 0.]]);
        assert!(rows[0].message.as_deref().unwrap().contains("distinct"));
        b.copper.push(copper_rect(
            "VCC",
            CopperKind::Via,
            "B.Cu",
            4.5,
            -0.5,
            5.5,
            0.5,
        ));
        assert!(power_via_array_readiness(&b, &[], &1.into()).is_empty());
    }

    /// A shared denial replaces warm output across every board review.
    /// Leaving the exhausted scope restores the same ordered reports.
    #[test]
    fn board_neighbors_retry() {
        let b = neighbor_field("USB_VCC_HV_SHIELD");
        let mut plain = neighbor_field("SIG");
        plain.copper.truncate(1);
        let run = || {
            [
                connector_return_path_readiness(&b, &[], &1.into(), &1.into()),
                decoupling_proximity_readiness(&b, &[], &1.into()),
                chassis_stitching_readiness(&b, &[], &1.into()),
                return_path_readiness(&b, &1.into(), &[]),
                power_via_array_readiness(&b, &[], &1.into()),
                board_edge_exposure(&b, &[], &0.into()),
                high_speed_edge_readiness(&b, &[], &1.into(), &0.into()),
                high_voltage_edge_readiness(&b, &[], &1.into(), &0.into()),
                edge_copper_pullback_readiness(&plain, &[], &1.into(), &0.into()),
                edge_stitching_readiness(&b, &[], &1.into(), &1.into(), &0.into()),
            ]
        };
        let warm = run();
        for (rows, check) in warm.iter().zip([
            "connector-return-path-readiness",
            "decoupling-proximity-readiness",
            "chassis-stitching-readiness",
            "return-path-readiness",
            "power-via-array-readiness",
            "board-edge-exposure",
            "high-speed-edge-readiness",
            "high-voltage-edge-readiness",
            "edge-copper-pullback-readiness",
            "edge-stitching-readiness",
        ]) {
            assert!(
                !rows.is_empty() && rows.iter().all(|r| r.check == check),
                "{check} {rows:?}"
            );
        }
        let denied = hypercurve::evaluate_with_budget(
            crate::PREDICATE_POLICY,
            hypercurve::WorkBudget::ZERO,
            || {
                crate::test_support::deny_refinement();
                for rows in run() {
                    assert_eq!(rows.len(), 1);
                    assert_eq!(rows[0].check, "geometry-uncertainty");
                    assert!(rows[0].message.as_ref().unwrap().contains("budget"));
                }
            },
        );
        assert!(denied.result.is_err());
        assert_eq!(
            serde_json::to_value(run()).unwrap(),
            serde_json::to_value(warm).unwrap()
        );
    }

    /// A denied outer scope invalidates the missing-outline shortcut.
    #[test]
    fn board_neighbors_denied_empty() {
        let b = board_with_copper(Vec::new());
        let run = || {
            [
                board_edge_exposure(&b, &[], &0.into()),
                high_speed_edge_readiness(&b, &[], &1.into(), &0.into()),
                edge_copper_pullback_readiness(&b, &[], &1.into(), &0.into()),
            ]
        };
        let denied = hypercurve::evaluate_with_budget(
            crate::PREDICATE_POLICY,
            hypercurve::WorkBudget::ZERO,
            || {
                crate::test_support::deny_refinement();
                for rows in run() {
                    assert_eq!(rows.len(), 1);
                    assert_eq!(rows[0].check, "geometry-uncertainty");
                    assert!(rows[0].message.as_ref().unwrap().contains("budget"));
                }
            },
        );
        assert!(denied.result.is_err());
        assert!(run().iter().all(Vec::is_empty));
    }

    /// Keep the pad anchor when only part of its disk crosses the board edge.
    #[test]
    fn board_edge_exposure_reports_copper_outside_outline() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.copper = vec![copper_disc("EDGE", CopperKind::Pad, [0.1, 5.0], 0.3)];

        let violations = board_edge_exposure(&board, &[], &crate::scalar::scalar("1.0e-9"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "board-edge-exposure");
        assert_eq!(violations[0].locations, vec![[0.1, 5.0]]);
    }

    /// Use retained grid bounds to accept a pad inside the rectangle.
    #[test]
    fn board_edge_exposure_accepts_retained_kicad_grid_for_rect_fast_path() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.copper = vec![copper_disc("SIG", CopperKind::Pad, [1.0, 5.0], 0.3)];
        let grid = SourceGridFacts::primitive_float_edge(SourceUnit::KiCadMillimeter);

        assert!(
            board_edge_exposure_with_grid(&board, &[], &crate::scalar::scalar("1.0e-9"), grid)
                .is_empty()
        );
    }

    /// An inset pad passes and a missing outline leaves no exposure comparison.
    #[test]
    fn board_edge_exposure_allows_inset_copper_or_missing_outline() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.copper = vec![copper_disc("SIG", CopperKind::Pad, [1.0, 5.0], 0.3)];

        assert!(board_edge_exposure(&board, &[], &crate::scalar::scalar("1.0e-9")).is_empty());
        assert!(
            board_edge_exposure(
                &board_with_copper(board.copper),
                &[],
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
    }

    /// Limit exposure reports to copper on requested layers.
    #[test]
    fn board_edge_exposure_respects_selected_layers() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.copper = vec![copper_disc_on_layer(
            "EDGE",
            CopperKind::Segment,
            "B.Cu",
            [0.1, 5.0],
            0.3,
        )];

        assert!(
            board_edge_exposure(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
        assert_eq!(
            board_edge_exposure(
                &board,
                &["B.Cu".to_string()],
                &crate::scalar::scalar("1.0e-9")
            )
            .len(),
            1
        );
    }

    /// Screen two thousand interior features within the rectangular-board time bound.
    #[test]
    fn board_edge_exposure_culls_rectangular_interior_copper_fields() {
        let mut board = board_with_outline(square(0.0, 0.0, 100.0, 100.0));
        board.copper = (0..2_000)
            .map(|index| {
                copper_disc(
                    &format!("SIG{index}"),
                    CopperKind::Pad,
                    [
                        5.0 + (index % 50) as f64 * 1.5,
                        5.0 + (index / 50) as f64 * 1.5,
                    ],
                    0.30,
                )
            })
            .collect();
        board.copper.push(copper_disc(
            "EDGE",
            CopperKind::Segment,
            [99.95, 50.0],
            0.30,
        ));

        let started = Instant::now();
        let violations = board_edge_exposure(&board, &[], &crate::scalar::scalar("1.0e-9"));

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed().as_secs_f64() < 2.0,
            "board-edge exposure should skip rectangular interior copper before exact difference"
        );
    }

    /// Flag a fast signal segment intruding into the requested edge band.
    #[test]
    fn high_speed_edge_readiness_reports_edge_rate_copper_near_outline() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.copper = vec![copper_line(
            "USB_D+",
            CopperKind::Segment,
            [0.10, 1.0],
            [0.90, 1.0],
            0.10,
        )];

        let violations = high_speed_edge_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.50"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "high-speed-edge-readiness");
    }

    /// Accept inset fast copper using the source rectangle and retained grid.
    #[test]
    fn high_speed_edge_readiness_accepts_retained_kicad_grid_for_edge_band() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.copper = vec![copper_line(
            "USB_D+",
            CopperKind::Segment,
            [2.0, 2.0],
            [3.0, 2.0],
            0.10,
        )];
        let grid = SourceGridFacts::primitive_float_edge(SourceUnit::KiCadMillimeter);

        assert!(
            high_speed_edge_readiness_with_grid(
                &board,
                &[],
                &crate::scalar::scalar("0.50"),
                &crate::scalar::scalar("1.0e-9"),
                grid
            )
            .is_empty()
        );
    }

    /// Skip ordinary signals at the edge and fast signals safely inside.
    #[test]
    fn high_speed_edge_readiness_allows_inset_or_low_speed_copper() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.copper = vec![
            copper_line("USB_D+", CopperKind::Segment, [2.0, 2.0], [3.0, 2.0], 0.10),
            copper_line("GPIO1", CopperKind::Segment, [0.10, 1.0], [0.90, 1.0], 0.10),
        ];

        assert!(
            high_speed_edge_readiness(
                &board,
                &[],
                &crate::scalar::scalar("0.50"),
                &crate::scalar::scalar("1.0e-9"),
            )
            .is_empty()
        );
    }

    /// Review the back-layer PCIe feature only when its layer is selected.
    #[test]
    fn high_speed_edge_readiness_respects_selected_layers() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.copper = vec![copper_line_on_layer(
            "PCIE_RX0",
            CopperKind::Segment,
            "B.Cu",
            [0.10, 1.0],
            [0.90, 1.0],
            0.10,
        )];

        assert!(
            high_speed_edge_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.50"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
        assert_eq!(
            high_speed_edge_readiness(
                &board,
                &["B.Cu".to_string()],
                &crate::scalar::scalar("0.50"),
                &crate::scalar::scalar("1.0e-9")
            )
            .len(),
            1
        );
    }

    /// Bound review time for two thousand fast signals inside a rectangular inset.
    #[test]
    fn high_speed_edge_readiness_culls_rectangular_interior_copper_fields() {
        let mut board = board_with_outline(square(0.0, 0.0, 100.0, 100.0));
        board.copper = (0..2_000)
            .map(|index| {
                copper_line(
                    &format!("USB_D{index}+"),
                    CopperKind::Segment,
                    [
                        5.0 + (index % 50) as f64 * 1.5,
                        5.0 + (index / 50) as f64 * 1.5,
                    ],
                    [
                        5.5 + (index % 50) as f64 * 1.5,
                        5.0 + (index / 50) as f64 * 1.5,
                    ],
                    0.10,
                )
            })
            .collect();
        board.copper.push(copper_line(
            "PCIE_RX0",
            CopperKind::Segment,
            [0.10, 50.0],
            [0.90, 50.0],
            0.10,
        ));

        let started = Instant::now();
        let violations = high_speed_edge_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.50"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed().as_secs_f64() < 2.0,
            "high-speed edge review should skip rectangular interior copper before exact difference"
        );
    }

    /// Report high-voltage copper crossing the 0.8 mm inset.
    #[test]
    fn high_voltage_edge_readiness_reports_hv_copper_near_outline() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.copper = vec![copper_line(
            "HV_400V",
            CopperKind::Segment,
            [0.20, 1.0],
            [0.90, 1.0],
            0.10,
        )];

        let violations = high_voltage_edge_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.80"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "high-voltage-edge-readiness");
    }

    /// Exclude low-voltage edge copper and high-voltage copper with ample margin.
    #[test]
    fn high_voltage_edge_readiness_allows_inset_or_low_voltage_copper() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.copper = vec![
            copper_line("HV_400V", CopperKind::Segment, [2.0, 2.0], [3.0, 2.0], 0.10),
            copper_line("GPIO1", CopperKind::Segment, [0.2, 1.0], [0.9, 1.0], 0.10),
        ];

        assert!(
            high_voltage_edge_readiness(
                &board,
                &[],
                &crate::scalar::scalar("0.80"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
    }

    /// Keep the back-layer mains report tied to layer selection.
    #[test]
    fn high_voltage_edge_readiness_respects_selected_layers() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.copper = vec![copper_line_on_layer(
            "MAINS_L",
            CopperKind::Segment,
            "B.Cu",
            [0.20, 1.0],
            [0.90, 1.0],
            0.10,
        )];

        assert!(
            high_voltage_edge_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.80"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
        assert_eq!(
            high_voltage_edge_readiness(
                &board,
                &["B.Cu".to_string()],
                &crate::scalar::scalar("0.80"),
                &crate::scalar::scalar("1.0e-9")
            )
            .len(),
            1
        );
    }

    /// Require pullback for an ordinary signal close to the outline.
    #[test]
    fn edge_copper_pullback_readiness_flags_non_edge_nets_near_outline() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.copper = vec![copper_line(
            "SIG1",
            CopperKind::Segment,
            [0.10, 1.0],
            [0.90, 1.0],
            0.10,
        )];

        let violations = edge_copper_pullback_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.50"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "edge-copper-pullback-readiness");
    }

    /// Use the retained grid when checking the gap to ordinary copper.
    #[test]
    fn edge_copper_pullback_readiness_accepts_retained_kicad_grid_for_boundary_distance() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.copper = vec![copper_line(
            "SIG1",
            CopperKind::Segment,
            [0.10, 1.0],
            [0.90, 1.0],
            0.10,
        )];
        let grid = SourceGridFacts::primitive_float_edge(SourceUnit::KiCadMillimeter);

        let violations = edge_copper_pullback_readiness_with_grid(
            &board,
            &[],
            &crate::scalar::scalar("0.50"),
            &crate::scalar::scalar("1.0e-9"),
            grid,
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "edge-copper-pullback-readiness");
    }

    /// Leave fast signals, edge fingers and chassis copper to their own checks.
    #[test]
    fn edge_copper_pullback_readiness_skips_edge_intent_nets() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.copper = vec![
            copper_line(
                "USB_D+",
                CopperKind::Segment,
                [0.10, 1.0],
                [0.90, 1.0],
                0.10,
            ),
            copper_line(
                "GOLD_EDGE_1",
                CopperKind::Segment,
                [0.10, 1.5],
                [0.90, 1.5],
                0.10,
            ),
            copper_line(
                "CHASSIS",
                CopperKind::Segment,
                [0.10, 2.0],
                [0.90, 2.0],
                0.10,
            ),
        ];

        assert!(
            edge_copper_pullback_readiness(
                &board,
                &[],
                &crate::scalar::scalar("0.50"),
                &crate::scalar::scalar("1.0e-9"),
            )
            .is_empty()
        );
    }

    /// Exclude pullback subjects outside the layer selection.
    #[test]
    fn edge_copper_pullback_readiness_respects_selected_layers() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.copper = vec![
            copper_line_on_layer(
                "SIG1",
                CopperKind::Segment,
                "B.Cu",
                [2.0, 2.0],
                [3.0, 2.0],
                0.10,
            ),
            copper_line_on_layer(
                "SIG1",
                CopperKind::Segment,
                "F.Cu",
                [0.10, 0.1],
                [0.90, 0.1],
                0.10,
            ),
        ];

        assert_eq!(
            edge_copper_pullback_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.50"),
                &crate::scalar::scalar("1.0e-9")
            )
            .len(),
            1
        );
        assert!(
            edge_copper_pullback_readiness(
                &board,
                &["B.Cu".to_string()],
                &crate::scalar::scalar("0.50"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
    }

    /// A nearby power via supplies no ground stitch for edge USB copper.
    #[test]
    fn edge_stitching_readiness_flags_high_speed_nets_near_edge_without_stitch() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.copper = vec![
            copper_line(
                "USB_D+",
                CopperKind::Segment,
                [0.10, 1.0],
                [0.90, 1.0],
                0.10,
            ),
            copper_disc("VDD", CopperKind::Via, [0.30, 1.0], 0.10),
        ];

        let violations = edge_stitching_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.50"),
            &crate::scalar::scalar("0.30"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "edge-stitching-readiness");
    }

    /// Exercise the retained grid with a PCIe edge subject.
    #[test]
    fn edge_stitching_readiness_accepts_retained_kicad_grid_for_edge_checks() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.copper = vec![
            copper_line(
                "PCIe_TX_P",
                CopperKind::Segment,
                [0.10, 1.0],
                [0.90, 1.0],
                0.10,
            ),
            copper_disc("VDD", CopperKind::Via, [0.30, 1.0], 0.10),
        ];
        let grid = SourceGridFacts::primitive_float_edge(SourceUnit::KiCadMillimeter);

        let violations = edge_stitching_readiness_with_grid(
            &board,
            &[],
            &crate::scalar::scalar("0.50"),
            &crate::scalar::scalar("0.30"),
            &crate::scalar::scalar("1.0e-9"),
            grid,
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "edge-stitching-readiness");
    }

    /// Ignore ordinary signals lacking a speed or RF hint.
    #[test]
    fn edge_stitching_readiness_skips_non_high_speed_or_rf_nets() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.copper = vec![
            copper_line("GPIO1", CopperKind::Segment, [0.10, 1.0], [0.90, 1.0], 0.10),
            copper_disc("GND", CopperKind::Via, [0.30, 1.0], 0.10),
        ];

        assert!(
            edge_stitching_readiness(
                &board,
                &[],
                &crate::scalar::scalar("0.50"),
                &crate::scalar::scalar("0.30"),
                &crate::scalar::scalar("1.0e-9"),
            )
            .is_empty()
        );
    }

    /// Restrict both edge subjects and potential stitches to selected layers.
    #[test]
    fn edge_stitching_readiness_respects_selected_layers() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.copper = vec![
            copper_line_on_layer(
                "USB_D+",
                CopperKind::Segment,
                "B.Cu",
                [0.10, 1.0],
                [0.90, 1.0],
                0.10,
            ),
            copper_disc_on_layer("GND", CopperKind::Via, "F.Cu", [0.30, 1.0], 0.10),
        ];

        assert!(
            edge_stitching_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.50"),
                &crate::scalar::scalar("0.30"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
        assert_eq!(
            edge_stitching_readiness(
                &board,
                &["B.Cu".to_string()],
                &crate::scalar::scalar("0.50"),
                &crate::scalar::scalar("0.30"),
                &crate::scalar::scalar("1.0e-9")
            )
            .len(),
            1
        );
    }

    /// A nearby ground via covers the antenna feature.
    #[test]
    fn edge_stitching_readiness_allows_nearby_ground_stitching_via() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.copper = vec![
            copper_line(
                "WIFI_ANT",
                CopperKind::Segment,
                [0.10, 1.0],
                [0.90, 1.0],
                0.10,
            ),
            copper_disc("GND", CopperKind::Via, [0.30, 1.0], 0.10),
            copper_line("VDD", CopperKind::Segment, [2.0, 1.0], [3.0, 1.0], 0.10),
        ];

        assert!(
            edge_stitching_readiness(
                &board,
                &[],
                &crate::scalar::scalar("0.50"),
                &crate::scalar::scalar("0.30"),
                &crate::scalar::scalar("1.0e-9"),
            )
            .is_empty()
        );
    }

    /// Preserve a missing stitch among two thousand distant ground vias.
    #[test]
    fn edge_stitching_readiness_culls_sparse_ground_vias() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.copper = (0..2_000)
            .map(|index| {
                copper_disc(
                    "GND",
                    CopperKind::Via,
                    [100.0 + index as f64 * 2.0, 50.0],
                    0.10,
                )
            })
            .chain([copper_line(
                "USB_D+",
                CopperKind::Segment,
                [0.10, 1.0],
                [0.90, 1.0],
                0.10,
            )])
            .collect();

        let start = Instant::now();
        let violations = edge_stitching_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.50"),
            &crate::scalar::scalar("0.30"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            start.elapsed().as_secs_f64() < 2.0,
            "edge stitching should index sparse ground-via fields"
        );
    }

    /// Each name triggers the high-speed and power heuristics on two layers.
    /// An unusable middle marker must not erase either neighbor's warning.
    #[test]
    fn board_net_layers_preserve_independent_findings() {
        let mut board = board_with_copper(
            ["C_CLK_VCC", "B_CLK_VCC", "A_CLK_VCC"]
                .into_iter()
                .flat_map(|net| {
                    ["F.Cu", "B.Cu"]
                        .map(|layer| copper_rect(net, CopperKind::Segment, layer, 0., 0., 1., 1.))
                })
                .collect(),
        );
        board.copper[2].location[1] = crate::scalar::scalar("1e400");
        for (name, rows) in [
            (
                "controlled-impedance-readiness",
                controlled_impedance_readiness(&board, &[]),
            ),
            (
                "high-current-readiness",
                high_current_readiness(&board, &[]),
            ),
            (
                "reference-plane-readiness",
                reference_plane_readiness(&board, &[]),
            ),
            ("power-plane-readiness", power_plane_readiness(&board, &[])),
        ] {
            assert_eq!(rows.len(), 3, "{name}: {rows:?}");
            assert_eq!(rows[1].check, "geometry-uncertainty");
            assert_eq!(rows[1].layers, ["F.Cu"]);
            assert!(rows[1].locations.is_empty());
            for (i, net) in [(0, "A_CLK_VCC"), (2, "C_CLK_VCC")] {
                assert_eq!(rows[i].check, name);
                assert!(rows[i].message.as_ref().unwrap().contains(net));
                assert_eq!(rows[i].layers, ["B.Cu", "F.Cu"]);
                assert_eq!(rows[i].locations, [[0.5, 0.5]; 2]);
            }
        }
    }

    /// A via on each layer and a same-net zone suffice for these three
    /// screens even when no finite marker exists. Invalid geometry still blocks.
    #[test]
    fn board_net_layers_require_sources_but_only_project_warnings() {
        let mut board = board_with_copper(vec![
            copper_rect("CLK_VCC", CopperKind::Via, "F.Cu", 0., 0., 1., 1.),
            copper_rect("CLK_VCC", CopperKind::Via, "B.Cu", 0., 0., 1., 1.),
            copper_rect("CLK_VCC", CopperKind::Zone, "B.Cu", 0., 0., 3., 3.),
        ]);
        board.copper[0].location[0] = crate::scalar::scalar("1e400");
        let review = |b: &BoardModel| {
            [
                controlled_impedance_readiness(b, &[]),
                high_current_readiness(b, &[]),
                power_plane_readiness(b, &[]),
            ]
        };
        assert!(review(&board).iter().all(Vec::is_empty));
        board.copper[1].region = board.copper[1]
            .region
            .clone()
            .with_exact_construction_error("missing via");
        for rows in review(&board) {
            assert_eq!(rows.len(), 1);
            assert_eq!(rows[0].check, "geometry-uncertainty");
            assert_eq!(rows[0].layers, ["B.Cu"]);
            assert!(rows[0].message.as_ref().unwrap().contains("missing via"));
        }
    }

    /// A failed ground construction cannot justify skipping the reference
    /// check. A second valid zone on another selected layer can.
    #[test]
    fn board_net_layers_need_a_valid_ground_witness() {
        let ground = copper_rect("GND", CopperKind::Zone, "B.Cu", 0., 0., 2., 2.);
        let mut failed = ground.clone();
        failed.region = failed.region.with_exact_construction_error("missing zone");
        let mut board = board_with_copper(vec![
            copper_rect("USB_DP", CopperKind::Segment, "F.Cu", 0., 0., 1., 1.),
            failed,
        ]);
        let rows = reference_plane_readiness(&board, &[]);
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].check, "geometry-uncertainty");
        assert!(rows[0].message.as_ref().unwrap().contains("missing zone"));
        board.copper.push(ground);
        assert!(reference_plane_readiness(&board, &[]).is_empty());
        let rows = reference_plane_readiness(&board, &["F.Cu".to_string()]);
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].check, "reference-plane-readiness");
    }

    /// A failed work scope blocks all four screens before they can publish
    /// cached counts or warnings. The same source remains usable on retry.
    #[test]
    fn board_net_layers_reject_denial_then_retry() {
        let board = board_with_copper(
            ["F.Cu", "B.Cu"]
                .map(|layer| copper_rect("CLK_VCC", CopperKind::Pad, layer, 0., 0., 1., 1.))
                .into(),
        );
        let review = || {
            [
                controlled_impedance_readiness(&board, &[]),
                reference_plane_readiness(&board, &[]),
                high_current_readiness(&board, &[]),
                power_plane_readiness(&board, &[]),
            ]
        };
        let before = review();
        assert!(
            before
                .iter()
                .all(|rows| rows.len() == 1 && rows[0].severity == crate::Severity::Warning)
        );
        let denied = hypercurve::evaluate_with_budget(
            crate::PREDICATE_POLICY,
            hypercurve::WorkBudget::ZERO,
            || {
                crate::test_support::deny_refinement();
                for rows in review() {
                    assert_eq!(rows.len(), 1);
                    assert_eq!(rows[0].check, "geometry-uncertainty");
                    assert!(rows[0].message.as_ref().unwrap().contains("budget"));
                }
            },
        );
        assert!(denied.result.is_err());
        for (old, retry) in before.iter().zip(review()) {
            assert_eq!(retry.len(), 1);
            assert_eq!(old[0].evidence_id, retry[0].evidence_id);
            assert_eq!(retry[0].severity, crate::Severity::Warning);
            assert_eq!(retry[0].layers, ["B.Cu", "F.Cu"]);
            assert_eq!(retry[0].locations, [[0.5, 0.5]; 2]);
            assert_eq!(retry[0].message, old[0].message);
        }
    }

    /// Report the two selected USB layers in lexical order when no via is present.
    #[test]
    fn controlled_impedance_readiness_reports_high_speed_net_layer_change_without_via() {
        let board = board_with_copper(vec![
            copper_line_on_layer(
                "USB_D+",
                CopperKind::Segment,
                "F.Cu",
                [0.0, 0.0],
                [1.0, 0.0],
                0.12,
            ),
            copper_line_on_layer(
                "USB_D+",
                CopperKind::Segment,
                "B.Cu",
                [2.0, 0.0],
                [3.0, 0.0],
                0.12,
            ),
        ]);

        let violations = controlled_impedance_readiness(&board, &[]);

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "controlled-impedance-readiness");
        assert_eq!(violations[0].layers, vec!["B.Cu", "F.Cu"]);
    }

    /// Ignore a multilayer GPIO and accept one same-net via for a clock transition.
    #[test]
    fn controlled_impedance_readiness_allows_low_speed_or_via_transitioned_nets() {
        let board = board_with_copper(vec![
            copper_line_on_layer(
                "GPIO1",
                CopperKind::Segment,
                "F.Cu",
                [0.0, 0.0],
                [1.0, 0.0],
                0.12,
            ),
            copper_line_on_layer(
                "GPIO1",
                CopperKind::Segment,
                "B.Cu",
                [2.0, 0.0],
                [3.0, 0.0],
                0.12,
            ),
            copper_line_on_layer(
                "CLK_OUT",
                CopperKind::Segment,
                "F.Cu",
                [0.0, 1.0],
                [1.0, 1.0],
                0.12,
            ),
            copper_line_on_layer(
                "CLK_OUT",
                CopperKind::Segment,
                "B.Cu",
                [2.0, 1.0],
                [3.0, 1.0],
                0.12,
            ),
            copper_disc("CLK_OUT", CopperKind::Via, [1.5, 1.0], 0.15),
        ]);

        assert!(controlled_impedance_readiness(&board, &[]).is_empty());
    }

    /// The PCIe signal changes layers only when both layers participate.
    #[test]
    fn controlled_impedance_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![
            copper_line_on_layer(
                "PCIE_TX0",
                CopperKind::Segment,
                "F.Cu",
                [0.0, 0.0],
                [1.0, 0.0],
                0.12,
            ),
            copper_line_on_layer(
                "PCIE_TX0",
                CopperKind::Segment,
                "B.Cu",
                [2.0, 0.0],
                [3.0, 0.0],
                0.12,
            ),
        ]);

        assert!(controlled_impedance_readiness(&board, &["F.Cu".to_string()]).is_empty());
        assert_eq!(
            controlled_impedance_readiness(&board, &["F.Cu".to_string(), "B.Cu".to_string()]).len(),
            1
        );
    }

    /// Two unit squares have boundary separation one and distinct source anchors.
    fn unit_pair(layer: &str) -> [CopperFeature; 2] {
        [
            copper_rect("USB_DP", CopperKind::Via, layer, 0., 0., 1., 1.),
            copper_rect("USB_DM", CopperKind::Via, layer, 2., 0., 3., 1.),
        ]
    }

    /// No marker is required to accept equal layer sets, via counts or closed gaps.
    #[test]
    fn differential_pair_balanced_needs_no_projection() {
        let mut board = board_with_copper(unit_pair("F.Cu").into());
        board.copper[0].location[0] = crate::scalar::scalar("1e400");
        assert!(differential_pair_readiness(&board, &[]).is_empty());
        assert!(differential_pair_via_symmetry_readiness(&board, &[]).is_empty());
        assert!(differential_pair_spacing_readiness(&board, &[], &1.into()).is_empty());
    }

    /// A missing report anchor blocks only its own pair, in sorted pair order.
    #[test]
    fn differential_pair_mate_and_via_failures_stay_local() {
        let mut board = board_with_copper(
            ["Z_N", "B_P", "A_DP"]
                .map(|name| copper_rect(name, CopperKind::Via, "F.Cu", 0., 0., 1., 1.))
                .into(),
        );
        board.copper[1].location[0] = crate::scalar::scalar("1e400");
        for (check, rows) in [
            (
                "differential-pair-readiness",
                differential_pair_readiness(&board, &[]),
            ),
            (
                "differential-pair-via-symmetry-readiness",
                differential_pair_via_symmetry_readiness(&board, &[]),
            ),
        ] {
            assert_eq!(rows.len(), 3, "{rows:?}");
            assert_eq!(rows[0].check, check);
            assert!(rows[0].message.as_ref().unwrap().contains("pair A "));
            assert_eq!(rows[1].check, "geometry-uncertainty");
            assert_eq!(rows[1].layers, ["F.Cu"]);
            assert!(rows[1].locations.is_empty());
            assert_eq!(rows[2].check, check);
            assert!(rows[2].message.as_ref().unwrap().contains("pair Z "));
        }
    }

    /// Keep warnings either side of a failed negative marker on the same pair.
    #[test]
    fn differential_pair_spacing_failure_is_layer_local() {
        let mut board = board_with_copper(
            ["B.Cu", "F.Cu", "In1.Cu"]
                .into_iter()
                .flat_map(unit_pair)
                .collect(),
        );
        board.copper[3].location[1] = crate::scalar::scalar("1e400");
        let rows = differential_pair_spacing_readiness(&board, &[], &0.into());
        assert_eq!(rows.len(), 3, "{rows:?}");
        assert_eq!(rows[1].check, "geometry-uncertainty");
        assert_eq!(rows[1].layers, ["F.Cu"]);
        assert!(rows[1].locations.is_empty());
        for (i, layer) in [(0, "B.Cu"), (2, "In1.Cu")] {
            assert_eq!(rows[i].check, "differential-pair-spacing-readiness");
            assert_eq!(rows[i].layers, [layer]);
            assert_eq!(rows[i].locations, [[0.5, 0.5], [2.5, 0.5]]);
        }
    }

    /// An unresolved comparison at equality cannot prove a loose pair, including in preview.
    #[test]
    fn differential_pair_spacing_needs_a_strict_excess() {
        let board = board_with_copper(unit_pair("F.Cu").into());
        let limit =
            crate::Scalar::one() + crate::test_support::terminal_zero(crate::Scalar::zero());
        assert_eq!(crate::scalar::compare(&crate::Scalar::one(), &limit), None);
        let verify = || {
            let rows = differential_pair_spacing_readiness(&board, &[], &limit);
            assert_eq!(rows.len(), 1, "{rows:?}");
            assert_eq!(rows[0].check, "geometry-uncertainty");
            assert_eq!(rows[0].layers, ["F.Cu"]);
            assert!(differential_pair_spacing_readiness(&board, &[], &1.into()).is_empty());
            let below = crate::scalar::scalar("0.999999999999999999");
            let warnings = differential_pair_spacing_readiness(&board, &[], &below);
            assert_eq!(warnings.len(), 1);
            assert_eq!(warnings[0].check, "differential-pair-spacing-readiness");
        };
        verify();
        hypercurve::CurvePreviewOptions::try_approximate_512(1., 1.)
            .unwrap()
            .evaluate(verify);
    }

    /// Shared work denial prevents publishing even a warm batch. A fresh attempt can succeed.
    #[test]
    fn differential_pair_denial_and_retry() {
        let board = board_with_copper(unit_pair("F.Cu").into());
        let review = || {
            [
                differential_pair_readiness(&board, &[]),
                differential_pair_via_symmetry_readiness(&board, &[]),
                differential_pair_spacing_readiness(&board, &[], &1.into()),
            ]
        };
        assert!(review().iter().all(Vec::is_empty));
        let denied = hypercurve::evaluate_with_budget(
            crate::PREDICATE_POLICY,
            hypercurve::WorkBudget::ZERO,
            || {
                crate::test_support::deny_refinement();
                for rows in review() {
                    assert_eq!(rows.len(), 1, "{rows:?}");
                    assert_eq!(rows[0].check, "geometry-uncertainty");
                    assert_eq!(rows[0].layers, ["test"]);
                    assert!(rows[0].message.as_ref().unwrap().contains("budget"));
                }
            },
        );
        assert!(denied.result.is_err());
        assert!(review().iter().all(Vec::is_empty));
    }

    /// A balanced layer set still needs valid sources. A failed construction
    /// blocks only its own pair, including when measuring the nearest gap.
    #[test]
    fn differential_pair_invalid_geometry_stays_visible() {
        let [positive, mut negative] = unit_pair("F.Cu");
        negative.region = negative
            .region
            .with_exact_construction_error("invalid mate");
        let mut copper = vec![positive, negative];
        for mut feature in unit_pair("B.Cu") {
            feature.net = feature.net.map(|net| net.replace("USB", "Z"));
            copper.push(feature);
        }
        let board = board_with_copper(copper);
        for rows in [
            differential_pair_readiness(&board, &[]),
            differential_pair_via_symmetry_readiness(&board, &[]),
        ] {
            assert_eq!(rows.len(), 1, "{rows:?}");
            assert_eq!(rows[0].check, "geometry-uncertainty");
            assert_eq!(rows[0].layers, ["F.Cu"]);
            assert!(rows[0].message.as_ref().unwrap().contains("invalid mate"));
        }
        let rows = differential_pair_spacing_readiness(&board, &[], &0.into());
        assert_eq!(rows.len(), 2, "{rows:?}");
        assert_eq!(rows[0].check, "geometry-uncertainty");
        assert_eq!(rows[0].layers, ["F.Cu"]);
        assert_eq!(rows[1].check, "differential-pair-spacing-readiness");
        assert_eq!(rows[1].layers, ["B.Cu"]);
    }

    /// Keep the first nearest witness on an exact tie. A distant marker that
    /// cannot be projected does not participate in the requested warning.
    #[test]
    fn differential_pair_spacing_uses_the_first_nearest_witness() {
        let [positive, negative] = unit_pair("F.Cu");
        let mut far = copper_rect("USB_N", CopperKind::Zone, "F.Cu", 10., 0., 12., 1.);
        far.location[1] = crate::scalar::scalar("1e400");
        let tied = copper_rect("USB_N", CopperKind::Pad, "F.Cu", -2., 0., -1., 1.);
        let board = board_with_copper(vec![far, negative, positive, tied]);
        let rows = differential_pair_spacing_readiness(&board, &[], &0.into());
        assert_eq!(rows.len(), 1, "{rows:?}");
        assert_eq!(rows[0].check, "differential-pair-spacing-readiness");
        assert_eq!(rows[0].locations, [[0.5, 0.5], [2.5, 0.5]]);
        for limit in [1.into(), crate::scalar::scalar("1e400")] {
            assert!(differential_pair_spacing_readiness(&board, &[], &limit).is_empty());
        }
    }

    /// Layer coverage and total via count do not require matching per-layer counts.
    #[test]
    fn differential_pair_via_totals_retain_repeated_entries() {
        let [p, n] = unit_pair("F.Cu");
        let [q, m] = unit_pair("B.Cu");
        let mut board = board_with_copper(vec![n, p.clone(), p.clone(), m.clone(), q, m]);
        assert!(differential_pair_via_symmetry_readiness(&board, &[]).is_empty());
        board.copper.push(p);
        let rows = differential_pair_via_symmetry_readiness(&board, &[]);
        assert_eq!(rows.len(), 1);
        assert!(
            rows[0]
                .message
                .as_ref()
                .unwrap()
                .contains("uneven via count 4:3")
        );
        assert_eq!(rows[0].layers, ["B.Cu", "F.Cu"]);
        assert_eq!(&rows[0].locations[..4], &[[0.5, 0.5]; 4]);
        assert_eq!(&rows[0].locations[4..], &[[2.5, 0.5]; 3]);
    }

    /// A lone USB D+ trace lacks its negative mate.
    #[test]
    fn differential_pair_readiness_reports_missing_mate() {
        let board = board_with_copper(vec![copper_line(
            "USB_D+",
            CopperKind::Segment,
            [0.0, 0.0],
            [1.0, 0.0],
            0.12,
        )]);

        let violations = differential_pair_readiness(&board, &[]);

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "differential-pair-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("missing its negative side"))
        );
    }

    /// Collect the sorted layer names when two conductors occupy different layers.
    #[test]
    fn differential_pair_readiness_reports_layer_mismatch() {
        let board = board_with_copper(vec![
            copper_line_on_layer(
                "PCIE_TX0_P",
                CopperKind::Segment,
                "F.Cu",
                [0.0, 0.0],
                [1.0, 0.0],
                0.12,
            ),
            copper_line_on_layer(
                "PCIE_TX0_N",
                CopperKind::Segment,
                "B.Cu",
                [0.0, 0.2],
                [1.0, 0.2],
                0.12,
            ),
        ]);

        let violations = differential_pair_readiness(&board, &[]);

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "differential-pair-readiness");
        assert_eq!(violations[0].layers, vec!["B.Cu", "F.Cu"]);
    }

    /// Accept matching USB layer sets independently of coupling geometry.
    #[test]
    fn differential_pair_readiness_allows_matched_pair_on_same_layer() {
        let board = board_with_copper(vec![
            copper_line("USB_D+", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.12),
            copper_line("USB_D-", CopperKind::Segment, [0.0, 0.2], [1.0, 0.2], 0.12),
        ]);

        assert!(differential_pair_readiness(&board, &[]).is_empty());
    }

    /// A lone back-layer conductor counts only when its layer is included.
    #[test]
    fn differential_pair_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![copper_line_on_layer(
            "LVDS_CLK_P",
            CopperKind::Segment,
            "B.Cu",
            [0.0, 0.0],
            [1.0, 0.0],
            0.12,
        )]);

        assert!(differential_pair_readiness(&board, &["F.Cu".to_string()]).is_empty());
        assert_eq!(
            differential_pair_readiness(&board, &["B.Cu".to_string()]).len(),
            1
        );
    }

    /// The 0.90 mm gap exceeds the 0.30 mm review limit.
    #[test]
    fn differential_pair_spacing_readiness_reports_loose_pair_gap() {
        let board = board_with_copper(vec![
            copper_line("USB_D+", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.10),
            copper_line("USB_D-", CopperKind::Segment, [0.0, 1.0], [1.0, 1.0], 0.10),
        ]);

        let violations =
            differential_pair_spacing_readiness(&board, &[], &crate::scalar::scalar("0.30"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "differential-pair-spacing-readiness");
    }

    /// A close USB match suffices even with unrelated copper on that layer.
    #[test]
    fn differential_pair_spacing_readiness_allows_close_or_unpaired_features() {
        let board = board_with_copper(vec![
            copper_line("USB_D+", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.10),
            copper_line(
                "USB_D-",
                CopperKind::Segment,
                [0.0, 0.20],
                [1.0, 0.20],
                0.10,
            ),
            copper_line("GPIO1", CopperKind::Segment, [0.0, 1.0], [1.0, 1.0], 0.10),
        ]);

        assert!(
            differential_pair_spacing_readiness(&board, &[], &crate::scalar::scalar("0.30"))
                .is_empty()
        );
    }

    /// One close pair must avoid the exhaustive nearest search among 1,600 remote traces.
    #[test]
    fn differential_pair_spacing_readiness_culls_large_passing_pair_fields() {
        let mut copper = vec![
            copper_line("USB_D+", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.10),
            copper_line(
                "USB_D-",
                CopperKind::Segment,
                [0.0, 0.20],
                [1.0, 0.20],
                0.10,
            ),
        ];
        for index in 0..800 {
            let x = 100.0 + index as f64 * 2.0;
            copper.push(copper_line(
                "USB_D+",
                CopperKind::Segment,
                [x, 10.0],
                [x + 0.5, 10.0],
                0.10,
            ));
            copper.push(copper_line(
                "USB_D-",
                CopperKind::Segment,
                [x, 20.0],
                [x + 0.5, 20.0],
                0.10,
            ));
        }
        let board = board_with_copper(copper);

        let started = std::time::Instant::now();
        let violations =
            differential_pair_spacing_readiness(&board, &[], &crate::scalar::scalar("0.30"));
        let elapsed = started.elapsed();

        assert!(violations.is_empty());
        assert!(
            elapsed < std::time::Duration::from_secs(2),
            "passing pair spacing should stop after a spatially nearby side match, took {elapsed:?}"
        );
    }

    /// Review the loose clock pair only when its back layer is selected.
    #[test]
    fn differential_pair_spacing_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![
            copper_line_on_layer(
                "LVDS_CLK_P",
                CopperKind::Segment,
                "B.Cu",
                [0.0, 0.0],
                [1.0, 0.0],
                0.10,
            ),
            copper_line_on_layer(
                "LVDS_CLK_N",
                CopperKind::Segment,
                "B.Cu",
                [0.0, 1.0],
                [1.0, 1.0],
                0.10,
            ),
        ]);

        assert!(
            differential_pair_spacing_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.30")
            )
            .is_empty()
        );
        assert_eq!(
            differential_pair_spacing_readiness(
                &board,
                &["B.Cu".to_string()],
                &crate::scalar::scalar("0.30")
            )
            .len(),
            1
        );
    }

    /// A single positive via remains unmatched despite traces on both sides.
    #[test]
    fn differential_pair_via_symmetry_readiness_reports_uneven_counts() {
        let board = board_with_copper(vec![
            copper_line(
                "PCIE_TX0_P",
                CopperKind::Segment,
                [0.0, 0.0],
                [1.0, 0.0],
                0.10,
            ),
            copper_disc("PCIE_TX0_P", CopperKind::Via, [0.5, -0.1], 0.12),
            copper_line(
                "PCIE_TX0_N",
                CopperKind::Segment,
                [0.0, 0.2],
                [1.0, 0.2],
                0.10,
            ),
        ]);

        let violations = differential_pair_via_symmetry_readiness(&board, &[]);

        assert_eq!(violations.len(), 1);
        assert_eq!(
            violations[0].check,
            "differential-pair-via-symmetry-readiness"
        );
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("asymmetric via symmetry"))
        );
    }

    /// Equal via counts cannot hide different layer sets.
    #[test]
    fn differential_pair_via_symmetry_readiness_reports_layer_mismatch() {
        let board = board_with_copper(vec![
            copper_disc_on_layer("PCIE_TX0_P", CopperKind::Via, "F.Cu", [0.0, 0.0], 0.12),
            copper_disc_on_layer("PCIE_TX0_N", CopperKind::Via, "B.Cu", [1.0, 0.0], 0.12),
        ]);

        let violations = differential_pair_via_symmetry_readiness(&board, &[]);

        assert_eq!(violations.len(), 1);
    }

    /// Paired segments supply no entries to via symmetry review.
    #[test]
    fn differential_pair_via_symmetry_readiness_ignores_non_via_features() {
        let board = board_with_copper(vec![
            copper_line(
                "PCIE_TX0_P",
                CopperKind::Segment,
                [0.0, 0.0],
                [1.0, 0.0],
                0.10,
            ),
            copper_line(
                "PCIE_TX0_N",
                CopperKind::Segment,
                [0.0, 0.2],
                [1.0, 0.2],
                0.10,
            ),
        ]);

        assert!(differential_pair_via_symmetry_readiness(&board, &[]).is_empty());
    }

    /// Accept one via per side on the same layer, regardless of center separation.
    #[test]
    fn differential_pair_via_symmetry_readiness_allows_balanced_pair_via_layers() {
        let board = board_with_copper(vec![
            copper_disc_on_layer("PCIE_TX0_P", CopperKind::Via, "F.Cu", [0.0, 0.0], 0.12),
            copper_disc_on_layer("PCIE_TX0_N", CopperKind::Via, "F.Cu", [1.0, 0.0], 0.12),
        ]);

        assert!(differential_pair_via_symmetry_readiness(&board, &[]).is_empty());
    }

    #[test]
    /// Require both unguarded differential conductors to be reviewed.
    fn differential_pair_return_readiness_reports_pair_without_same_layer_ground_guard() {
        let board = board_with_copper(vec![
            copper_line("USB_D+", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.10),
            copper_line(
                "USB_D-",
                CopperKind::Segment,
                [0.0, 0.20],
                [1.0, 0.20],
                0.10,
            ),
        ]);

        let violations =
            differential_pair_return_readiness(&board, &[], &crate::scalar::scalar("0.30"));

        assert_eq!(violations.len(), 2);
        assert!(
            violations
                .iter()
                .all(|violation| violation.check == "differential-pair-return-readiness")
        );
    }

    #[test]
    /// Accept the nearby reference and exclude a name without a polarity suffix.
    fn differential_pair_return_readiness_allows_guarded_or_unpaired_copper() {
        let board = board_with_copper(vec![
            copper_line("USB_D+", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.10),
            copper_line(
                "USB_D-",
                CopperKind::Segment,
                [0.0, 0.20],
                [1.0, 0.20],
                0.10,
            ),
            copper_line("GND", CopperKind::Segment, [0.0, -0.20], [1.0, -0.20], 0.10),
            copper_line("GND", CopperKind::Segment, [0.0, 0.40], [1.0, 0.40], 0.10),
            copper_line("GPIO1", CopperKind::Segment, [2.0, 0.0], [3.0, 0.0], 0.10),
        ]);

        assert!(
            differential_pair_return_readiness(&board, &[], &crate::scalar::scalar("0.30"))
                .is_empty()
        );
    }

    #[test]
    /// Exclude unselected back-side conductors from return review.
    fn differential_pair_return_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![copper_line_on_layer(
            "LVDS_CLK_P",
            CopperKind::Segment,
            "B.Cu",
            [0.0, 0.0],
            [1.0, 0.0],
            0.10,
        )]);

        assert!(
            differential_pair_return_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.30")
            )
            .is_empty()
        );
        assert_eq!(
            differential_pair_return_readiness(
                &board,
                &["B.Cu".to_string()],
                &crate::scalar::scalar("0.30")
            )
            .len(),
            1
        );
    }

    #[test]
    /// Require the nearby reference among distant ground traces.
    fn differential_pair_return_readiness_culls_sparse_ground_fields() {
        let mut copper = vec![
            copper_line("USB_D+", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.10),
            copper_line(
                "USB_D-",
                CopperKind::Segment,
                [0.0, 0.20],
                [1.0, 0.20],
                0.10,
            ),
        ];
        for index in 0..2_000 {
            let x = 100.0 + index as f64 * 0.50;
            copper.push(copper_disc("GND", CopperKind::Via, [x, 10.0], 0.12));
        }
        let board = board_with_copper(copper);
        let start = Instant::now();

        let violations =
            differential_pair_return_readiness(&board, &[], &crate::scalar::scalar("0.30"));

        assert_eq!(violations.len(), 2);
        assert!(
            start.elapsed().as_secs_f64() < 2.0,
            "differential return lookup should index sparse same-layer ground fields"
        );
    }

    /// Use identical two-unit squares with independent exact anchors.
    /// The rays from the true overlap center meet at 45 degrees.
    fn trace_square_pair(x: crate::Scalar) -> BoardModel {
        let region = crate::geometry::rectangle_region(
            &[x.clone(), 0.into()],
            &[2.into(), 2.into()],
            &0.into(),
        )
        .unwrap();
        let mut board = board_with_copper(vec![
            copper_rect("SIG", CopperKind::Segment, "F.Cu", -1., -1., 1., 1.),
            copper_rect("SIG", CopperKind::Segment, "F.Cu", -1., -1., 1., 1.),
        ]);
        for (i, f) in board.copper.iter_mut().enumerate() {
            f.region = PcbRegion::new(region.clone(), None);
            f.location = [&x + crate::Scalar::one(), (i as i32).into()];
        }
        board
    }

    /// The midpoint 2^53 + 1 rounds down in the report. Using the rounded
    /// center for the predicate would shrink the angle below 30 degrees.
    #[test]
    fn trace_junction_acid_trap_uses_native_center() {
        let board = trace_square_pair(crate::scalar::scalar("9007199254740993"));
        let review =
            |limit: i32| trace_junction_acid_trap_readiness(&board, &[], &limit.into(), &0.into());
        assert!(review(30).is_empty());
        assert!(review(45).is_empty());
        let rows = review(46);
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].check, "acid-trap-trace-junction");
        assert_eq!(
            rows[0].locations,
            [
                [9007199254740992., 0.],
                [9007199254740994., 0.],
                [9007199254740994., 1.]
            ]
        );
    }

    /// An unresolved ordering at the angular threshold cannot certify
    /// a warning, even when the caller accepts preview geometry.
    #[test]
    fn trace_junction_acid_trap_requires_decided_limit() {
        let board = trace_square_pair(0.into());
        let limit =
            crate::Scalar::from(45) + crate::test_support::terminal_zero(crate::Scalar::zero());
        let verify = || {
            let rows = trace_junction_acid_trap_readiness(&board, &[], &limit, &0.into());
            assert_eq!(rows.len(), 1);
            assert_eq!(rows[0].check, "geometry-uncertainty");
            assert_eq!(rows[0].layers, ["F.Cu"]);
            assert!(rows[0].locations.is_empty());
        };
        verify();
        hypercurve::CurvePreviewOptions::try_approximate_512(1., 1.)
            .unwrap()
            .evaluate(verify);
    }

    /// Remote geometry only needs finite rings when both thresholds pass.
    #[test]
    fn trace_junction_acid_trap_defers_projection() {
        let board = trace_square_pair(crate::scalar::scalar("1e400"));
        for (angle, area) in [(30, 0), (60, 4)] {
            let rows = trace_junction_acid_trap_readiness(&board, &[], &angle.into(), &area.into());
            assert!(rows.is_empty(), "{rows:?}");
        }
        let rows = trace_junction_acid_trap_readiness(&board, &[], &60.into(), &0.into());
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].check, "geometry-uncertainty");
        assert_eq!(rows[0].layers, ["F.Cu"]);
    }

    /// Native intersection failure belongs to its pair. A distant
    /// independent net keeps the same warning and ordered markers.
    #[test]
    fn trace_junction_acid_trap_preserves_other_nets() {
        let mut board = trace_square_pair(0.into());
        let mut other = trace_square_pair(10.into());
        for f in &mut other.copper {
            f.net = Some("OTHER".into());
        }
        board.copper[0].region = board.copper[0]
            .region
            .clone()
            .with_exact_construction_error("failed trace");
        board.copper.extend(other.copper);
        let rows = trace_junction_acid_trap_readiness(&board, &[], &60.into(), &0.into());
        assert_eq!(rows.len(), 2, "{rows:?}");
        assert_eq!(rows[0].check, "geometry-uncertainty");
        assert!(rows[0].message.as_ref().unwrap().contains("failed trace"));
        assert_eq!(rows[1].check, "acid-trap-trace-junction");
        assert_eq!(rows[1].locations, [[10., 0.], [11., 0.], [11., 1.]]);
    }

    /// A filtered overlap still has zero material spacing. Gold contacts
    /// always require both markers, including on a polygon warning.
    #[test]
    fn gold_finger_spacing_readiness_preserves_containment() {
        let board = board_with_copper(vec![
            copper_rect("EDGE_A", CopperKind::Pad, "F.Cu", 0., 0., 4., 4.),
            copper_rect("EDGE_B", CopperKind::Segment, "F.Cu", 1., 1., 2., 2.),
        ]);
        for cutoff in [1, 0] {
            let rows = gold_finger_spacing_readiness(&board, &[], &0.into(), &cutoff.into());
            assert_eq!(rows.len(), 1);
            assert_eq!(rows[0].check, "gold-finger-spacing-readiness");
            assert_eq!(rows[0].locations, [[2., 2.], [1.5, 1.5]]);
            assert_eq!(rows[0].polygons.len(), (1 - cutoff) as usize);
        }
    }

    /// A failed finger marker cannot mask unrelated warnings on either side.
    #[test]
    fn gold_finger_spacing_readiness_preserves_adjacent_pairs() {
        let mut board = clearance_pairs(false);
        for (i, f) in board.copper.iter_mut().enumerate() {
            f.net = Some(format!("EDGE_{i}"));
        }
        board.copper[2].location[0] = crate::scalar::scalar("1e400");
        let rows = gold_finger_spacing_readiness(&board, &[], &1.into(), &0.into());
        assert_eq!(rows.len(), 3, "{rows:?}");
        assert_eq!(rows[0].locations, [[0.5, 0.5], [2.5, 0.5]]);
        assert_eq!(rows[1].check, "geometry-uncertainty");
        assert_eq!(rows[1].layers, ["F.Cu"]);
        assert_eq!(rows[2].locations, [[20.5, 0.5], [22.5, 0.5]]);
    }

    /// An exact reference can cover the subject even when neither
    /// region can be drawn. A distant reference leaves the area gate.
    #[test]
    fn reference_plane_void_readiness_needs_no_remote_drawing() {
        let mut board = trace_square_pair(crate::scalar::scalar("1e400"));
        board.copper[0].net = Some("USB".into());
        board.copper[1].net = Some("GND".into());
        board.copper[1].layer = "B.Cu".into();
        board.copper[1].kind = CopperKind::Zone;
        assert!(reference_plane_void_readiness(&board, &[], &0.into()).is_empty());
        board.copper[1] = copper_rect("GND", CopperKind::Zone, "B.Cu", 0., 0., 1., 1.);
        assert!(reference_plane_void_readiness(&board, &[], &4.into()).is_empty());
        let rows = reference_plane_void_readiness(&board, &[], &0.into());
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].check, "geometry-uncertainty");
        assert_eq!(rows[0].layers, ["F.Cu", "KiCad ground zones"]);
    }

    /// Leave a valid warning on each side of a failed high-speed feature.
    #[test]
    fn reference_plane_void_readiness_keeps_other_signals() {
        let mut board = board_with_copper(vec![
            copper_rect("USB", CopperKind::Segment, "F.Cu", 0., 0., 1., 1.),
            copper_rect("HDMI", CopperKind::Pad, "F.Cu", 2., 0., 3., 1.),
            copper_rect("TX", CopperKind::Segment, "F.Cu", 4., 0., 5., 1.),
            copper_rect("GND", CopperKind::Zone, "B.Cu", 8., 0., 9., 1.),
        ]);
        board.copper[1].region = board.copper[1]
            .region
            .clone()
            .with_exact_construction_error("failed signal");
        let rows = reference_plane_void_readiness(&board, &[], &0.into());
        assert_eq!(rows.len(), 3, "{rows:?}");
        assert_eq!(rows[0].locations, [[0.5, 0.5]]);
        assert_eq!(rows[1].check, "geometry-uncertainty");
        assert!(rows[1].message.as_ref().unwrap().contains("failed signal"));
        assert_eq!(rows[2].locations, [[4.5, 0.5]]);
    }

    /// The limit is exclusive even at a right angle. A wider limit
    /// admits that angle without describing it as acute. Neither an
    /// absent arm nor a different layer creates a junction.
    #[test]
    fn board_grid_junction_boundaries() {
        let mut board = trace_square_pair(0.into());
        let review = |board: &BoardModel, limit: i32| {
            trace_junction_acid_trap_readiness(board, &[], &limit.into(), &0.into())
        };
        board.copper[1].location = [0.into(), 1.into()];
        assert!(review(&board, 90).is_empty());
        let rows = review(&board, 91);
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].locations, [[0., 0.], [1., 0.], [0., 1.]]);
        assert!(!rows[0].message.as_ref().unwrap().contains("acute"));
        board.copper[1].layer = "B.Cu".into();
        assert!(review(&board, 91).is_empty());
        board.copper[1].layer = "F.Cu".into();
        board.copper[1].location = [0.into(), 0.into()];
        assert!(review(&board, 91).is_empty());
        board.copper[1].location = [1.into(), 1.into()];
        for f in &mut board.copper {
            f.net = None;
        }
        assert!(review(&board, 91).is_empty());
    }

    /// Overlapping references cover [0, 2] and [3, 4] across layers.
    /// Exactly one square millimeter remains. A failed contributing
    /// zone must never be silently omitted from the union.
    #[test]
    fn board_grid_zone_union_and_failure() {
        let mut board = board_with_copper(vec![
            copper_rect("USB", CopperKind::Segment, "F.Cu", 0., 0., 4., 1.),
            copper_rect("GND", CopperKind::Zone, "B.Cu", 0., 0., 1.5, 1.),
            copper_rect("PGND", CopperKind::Zone, "In1.Cu", 0.5, 0., 2., 1.),
            copper_rect("GND", CopperKind::Zone, "B.Cu", 3., 0., 4., 1.),
        ]);
        let review = |board: &BoardModel, area: i32| {
            reference_plane_void_readiness(board, &[], &area.into())
        };
        let rows = review(&board, 0);
        assert_eq!(rows.len(), 1, "{rows:?}");
        assert_eq!(rows[0].check, "reference-plane-void-readiness");
        assert_eq!(rows[0].polygons.len(), 1);
        assert!(review(&board, 1).is_empty());
        board.copper[2].region = board.copper[2]
            .region
            .clone()
            .with_exact_construction_error("bad zone");
        let rows = review(&board, 0);
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].check, "geometry-uncertainty");
        assert!(rows[0].message.as_ref().unwrap().contains("bad zone"));
    }

    /// An exhausted outer scope blocks all six reports. A fresh attempt
    /// must recover the original warnings, markers and polygons in order.
    #[test]
    fn board_grid_denial_and_retry() {
        let traces = trace_square_pair(0.into());
        let mut board = board_with_outline(square(0., 0., 20., 20.));
        board.copper = vec![
            copper_rect("EDGE_A", CopperKind::Pad, "F.Cu", 4., 4., 5., 5.),
            copper_rect("EDGE_B", CopperKind::Pad, "F.Cu", 6., 4., 7., 5.),
            copper_rect("EDGE_A", CopperKind::Via, "F.Cu", 9., 4., 10., 5.),
            copper_rect("USB", CopperKind::Segment, "F.Cu", 1., 0., 2., 1.),
            copper_rect("GND", CopperKind::Zone, "B.Cu", 3., 0., 4., 1.),
        ];
        board.drills.push(DrillFeature {
            location: [4.into(), 4.into()],
            diameter: 1.into(),
            net: None,
            plated: false,
        });
        let review = || {
            [
                trace_junction_acid_trap_readiness(&traces, &[], &60.into(), &0.into()),
                reference_plane_void_readiness(&board, &[], &0.into()),
                gold_finger_spacing_readiness(&board, &[], &1.into(), &0.into()),
                gold_finger_readiness(&board, &[]),
                gold_finger_edge_readiness(&board, &[], &1.into()),
                gold_finger_drill_keepout_readiness(&board, &[], &[], &0.into(), &0.into()),
            ]
        };
        let expected = review();
        assert_eq!(expected.each_ref().map(Vec::len), [1, 1, 1, 1, 2, 1]);
        assert!(
            expected
                .iter()
                .flatten()
                .all(|row| row.severity == crate::Severity::Warning)
        );
        let denied = hypercurve::evaluate_with_budget(
            crate::PREDICATE_POLICY,
            hypercurve::WorkBudget::ZERO,
            || {
                crate::test_support::deny_refinement();
                for rows in review() {
                    assert_eq!(rows.len(), 1);
                    assert_eq!(rows[0].check, "geometry-uncertainty");
                    assert!(rows[0].message.as_ref().unwrap().contains("budget"));
                }
            },
        );
        assert!(denied.result.is_err());
        assert_eq!(
            serde_json::to_value(review()).unwrap(),
            serde_json::to_value(expected).unwrap()
        );
    }

    /// Two tracks meeting at 20 degrees produce one same-net junction warning.
    #[test]
    fn trace_junction_acid_trap_reports_acute_same_net_segments() {
        let shallow_angle_degrees = 20.0_f64;
        let board = board_with_copper(vec![
            copper_line("SIG", CopperKind::Segment, [0.0, 0.0], [2.0, 0.0], 0.12),
            copper_line(
                "SIG",
                CopperKind::Segment,
                [0.0, 0.0],
                [
                    2.0 * shallow_angle_degrees.to_radians().cos(),
                    2.0 * shallow_angle_degrees.to_radians().sin(),
                ],
                0.12,
            ),
        ]);

        let violations = trace_junction_acid_trap_readiness(
            &board,
            &[],
            &crate::scalar::scalar("30.0"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "acid-trap-trace-junction");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("acute"))
        );
    }

    /// Exclude an obtuse junction and a close crossing on different nets.
    #[test]
    fn trace_junction_acid_trap_allows_obtuse_or_different_net_segments() {
        let obtuse = board_with_copper(vec![
            copper_line("SIG", CopperKind::Segment, [0.0, 0.0], [2.0, 0.0], 0.12),
            copper_line("SIG", CopperKind::Segment, [0.0, 0.0], [-1.0, 1.0], 0.12),
        ]);
        let different_net = board_with_copper(vec![
            copper_line("A", CopperKind::Segment, [0.0, 0.0], [2.0, 0.0], 0.12),
            copper_line("B", CopperKind::Segment, [0.0, 0.0], [2.0, 0.2], 0.12),
        ]);

        assert!(
            trace_junction_acid_trap_readiness(
                &obtuse,
                &[],
                &crate::scalar::scalar("30.0"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
        assert!(
            trace_junction_acid_trap_readiness(
                &different_net,
                &[],
                &crate::scalar::scalar("30.0"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
    }

    /// Keep the timed review of 2,000 separated parallel segments sparse.
    #[test]
    fn trace_junction_acid_trap_culls_sparse_segment_fields() {
        let mut copper = Vec::new();
        for index in 0..2_000 {
            let y = index as f64 * 0.50;
            copper.push(copper_line(
                "SIG",
                CopperKind::Segment,
                [100.0, y],
                [101.0, y],
                0.10,
            ));
        }
        let board = board_with_copper(copper);
        let start = Instant::now();

        let violations = trace_junction_acid_trap_readiness(
            &board,
            &[],
            &crate::scalar::scalar("30.0"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert!(violations.is_empty());
        assert!(
            start.elapsed().as_secs_f64() < 2.0,
            "trace-junction acid-trap review should index sparse same-net segment fields"
        );
    }

    /// A USB trace alone lacks the selected ground-zone witness.
    #[test]
    fn reference_plane_readiness_reports_high_speed_without_ground_zone() {
        let board = board_with_copper(vec![copper_line(
            "USB_D+",
            CopperKind::Segment,
            [0.0, 0.0],
            [1.0, 0.0],
            0.12,
        )]);

        let violations = reference_plane_readiness(&board, &[]);

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "reference-plane-readiness");
    }

    /// Recognize a front-layer GND zone for the clock screen.
    #[test]
    fn reference_plane_readiness_allows_ground_zone() {
        let board = board_with_copper(vec![
            copper_line("CLK_OUT", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.12),
            copper_rect("GND", CopperKind::Zone, "F.Cu", -1.0, -1.0, 2.0, 1.0),
        ]);

        assert!(reference_plane_readiness(&board, &[]).is_empty());
    }

    /// Only the selected back-layer clock can require a ground zone here.
    #[test]
    fn reference_plane_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![copper_line_on_layer(
            "HDMI_CLK",
            CopperKind::Segment,
            "B.Cu",
            [0.0, 0.0],
            [1.0, 0.0],
            0.12,
        )]);

        assert!(reference_plane_readiness(&board, &["F.Cu".to_string()]).is_empty());
        assert_eq!(
            reference_plane_readiness(&board, &["B.Cu".to_string()]).len(),
            1
        );
    }

    /// Flag USB material extending past the back-layer ground zone.
    #[test]
    fn reference_plane_void_readiness_reports_high_speed_copper_outside_ground_zone() {
        let board = board_with_copper(vec![
            copper_line("USB_D+", CopperKind::Segment, [0.0, 0.0], [2.0, 0.0], 0.12),
            copper_rect("GND", CopperKind::Zone, "B.Cu", -0.5, -0.5, 0.5, 0.5),
        ]);

        let violations =
            reference_plane_void_readiness(&board, &[], &crate::scalar::scalar("1.0e-9"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "reference-plane-void-readiness");
    }

    /// Leave covered USB copper and ordinary GPIO outside the findings.
    #[test]
    fn reference_plane_void_readiness_allows_covered_or_low_speed_copper() {
        let board = board_with_copper(vec![
            copper_line("USB_D+", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.12),
            copper_line("GPIO1", CopperKind::Segment, [2.0, 0.0], [3.0, 0.0], 0.12),
            copper_rect("GND", CopperKind::Zone, "B.Cu", -1.0, -1.0, 4.0, 1.0),
        ]);

        assert!(
            reference_plane_void_readiness(&board, &[], &crate::scalar::scalar("1.0e-9"))
                .is_empty()
        );
    }

    /// Exclude back-layer HDMI when only the front layer is selected.
    #[test]
    fn reference_plane_void_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![
            copper_line_on_layer(
                "HDMI_CLK",
                CopperKind::Segment,
                "B.Cu",
                [0.0, 0.0],
                [1.0, 0.0],
                0.12,
            ),
            copper_rect("GND", CopperKind::Zone, "F.Cu", -1.0, -1.0, 2.0, 1.0),
        ]);

        assert!(
            reference_plane_void_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
        assert_eq!(
            reference_plane_void_readiness(
                &board,
                &["F.Cu".to_string(), "B.Cu".to_string()],
                &crate::scalar::scalar("1.0e-9")
            )
            .len(),
            0
        );
    }

    /// Find the covering zone among 2,000 remote references within the time bound.
    #[test]
    fn reference_plane_void_readiness_culls_sparse_ground_zones() {
        let mut copper = (0..2_000)
            .map(|index| {
                let x = 100.0 + (index % 100) as f64 * 3.0;
                let y = (index / 100) as f64 * 3.0;
                copper_rect("GND", CopperKind::Zone, "B.Cu", x, y, x + 0.5, y + 0.5)
            })
            .collect::<Vec<_>>();
        copper.push(copper_line(
            "USB_D+",
            CopperKind::Segment,
            [0.0, 0.0],
            [1.0, 0.0],
            0.12,
        ));
        copper.push(copper_rect(
            "GND",
            CopperKind::Zone,
            "B.Cu",
            -1.0,
            -1.0,
            2.0,
            1.0,
        ));
        let board = board_with_copper(copper);

        let started = std::time::Instant::now();
        let violations =
            reference_plane_void_readiness(&board, &[], &crate::scalar::scalar("1.0e-9"));

        assert!(violations.is_empty());
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "reference-plane void should index sparse ground zones before exact subtraction"
        );
    }

    #[test]
    /// Flag a zone without an eligible anchor on its layer.
    fn orphaned_zone_readiness_reports_zone_without_same_net_anchor() {
        let board = board_with_copper(vec![copper_rect(
            "GND",
            CopperKind::Zone,
            "F.Cu",
            -1.0,
            -1.0,
            1.0,
            1.0,
        )]);

        let violations = orphaned_zone_readiness(&board, &[], &crate::scalar::scalar("0.10"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "orphaned-zone-readiness");
    }

    #[test]
    /// Accept direct overlap or a small allowed boundary gap.
    fn orphaned_zone_readiness_allows_intersecting_or_near_same_net_anchor() {
        let board = board_with_copper(vec![
            copper_rect("GND", CopperKind::Zone, "F.Cu", -1.0, -1.0, 1.0, 1.0),
            copper_disc("GND", CopperKind::Via, [0.0, 0.0], 0.12),
            copper_rect("VBUS", CopperKind::Zone, "F.Cu", 2.0, 2.0, 3.0, 3.0),
            copper_line("VBUS", CopperKind::Segment, [3.05, 2.5], [3.5, 2.5], 0.10),
        ]);

        assert!(orphaned_zone_readiness(&board, &[], &crate::scalar::scalar("0.10")).is_empty());
    }

    #[test]
    /// Restrict zone review to the requested copper layer.
    fn orphaned_zone_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![copper_rect(
            "GND",
            CopperKind::Zone,
            "B.Cu",
            -1.0,
            -1.0,
            1.0,
            1.0,
        )]);

        assert!(
            orphaned_zone_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.10")
            )
            .is_empty()
        );
        assert_eq!(
            orphaned_zone_readiness(
                &board,
                &["B.Cu".to_string()],
                &crate::scalar::scalar("0.10")
            )
            .len(),
            1
        );
    }

    #[test]
    /// Retain the nearby same-net anchor among remote candidates.
    fn orphaned_zone_readiness_culls_sparse_anchor_fields() {
        let mut copper = (0..2_000)
            .map(|index| {
                let x = 100.0 + (index % 100) as f64 * 3.0;
                let y = (index / 100) as f64 * 3.0;
                copper_disc("GND", CopperKind::Via, [x, y], 0.10)
            })
            .collect::<Vec<_>>();
        copper.push(copper_rect(
            "GND",
            CopperKind::Zone,
            "F.Cu",
            -1.0,
            -1.0,
            1.0,
            1.0,
        ));
        copper.push(copper_disc("GND", CopperKind::Via, [0.0, 0.0], 0.12));
        let board = board_with_copper(copper);

        let started = std::time::Instant::now();
        let violations = orphaned_zone_readiness(&board, &[], &crate::scalar::scalar("0.10"));

        assert!(violations.is_empty());
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "orphaned-zone readiness should index sparse anchors before exact zone connectivity"
        );
    }

    #[test]
    /// Require a marker for each of the two separated routing pieces.
    fn same_net_island_readiness_reports_disconnected_same_layer_copper() {
        let board = board_with_copper(vec![
            copper_line("GPIO1", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.10),
            copper_line("GPIO1", CopperKind::Segment, [3.0, 0.0], [4.0, 0.0], 0.10),
        ]);

        let violations = same_net_island_readiness(&board, &[], &crate::scalar::scalar("0.10"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "same-net-island-readiness");
        assert_eq!(violations[0].locations.len(), 2);
    }

    #[test]
    /// Accept touching traces and keep independent layers separate.
    fn same_net_island_readiness_allows_touching_or_different_layer_copper() {
        let board = board_with_copper(vec![
            copper_line("GPIO1", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.10),
            copper_line("GPIO1", CopperKind::Segment, [1.0, 0.0], [2.0, 0.0], 0.10),
            copper_line_on_layer(
                "GPIO1",
                CopperKind::Segment,
                "B.Cu",
                [3.0, 0.0],
                [4.0, 0.0],
                0.10,
            ),
        ]);

        assert!(same_net_island_readiness(&board, &[], &crate::scalar::scalar("0.10")).is_empty());
    }

    #[test]
    /// Limit disconnected-group reporting to selected layers.
    fn same_net_island_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![
            copper_line_on_layer(
                "GPIO1",
                CopperKind::Segment,
                "B.Cu",
                [0.0, 0.0],
                [1.0, 0.0],
                0.10,
            ),
            copper_line_on_layer(
                "GPIO1",
                CopperKind::Segment,
                "B.Cu",
                [3.0, 0.0],
                [4.0, 0.0],
                0.10,
            ),
        ]);

        assert!(
            same_net_island_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.10")
            )
            .is_empty()
        );
        assert_eq!(
            same_net_island_readiness(
                &board,
                &["B.Cu".to_string()],
                &crate::scalar::scalar("0.10")
            )
            .len(),
            1
        );
    }

    #[test]
    /// Keep all two thousand isolated markers within the sparse time limit.
    fn same_net_island_readiness_culls_sparse_same_net_fields() {
        let mut copper = Vec::new();
        for index in 0..2_000 {
            let x = index as f64 * 2.0;
            copper.push(copper_line(
                "GPIO1",
                CopperKind::Segment,
                [x, 0.0],
                [x + 0.5, 0.0],
                0.10,
            ));
        }
        let board = board_with_copper(copper);
        let start = Instant::now();

        let violations = same_net_island_readiness(&board, &[], &crate::scalar::scalar("0.10"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].locations.len(), 2_000);
        assert!(
            start.elapsed().as_secs_f64() < 2.0,
            "same-net island connectivity should index sparse copper fields"
        );
    }

    /// One VBUS via leaves the two-layer power transition below the redundancy threshold.
    #[test]
    fn high_current_readiness_reports_power_net_layer_change_with_single_via() {
        let board = board_with_copper(vec![
            copper_line_on_layer(
                "VBUS",
                CopperKind::Segment,
                "F.Cu",
                [0.0, 0.0],
                [1.0, 0.0],
                0.35,
            ),
            copper_line_on_layer(
                "VBUS",
                CopperKind::Segment,
                "B.Cu",
                [2.0, 0.0],
                [3.0, 0.0],
                0.35,
            ),
            copper_disc("VBUS", CopperKind::Via, [1.5, 0.0], 0.15),
        ]);

        let violations = high_current_readiness(&board, &[]);

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "high-current-readiness");
        assert_eq!(violations[0].layers, vec!["B.Cu", "F.Cu"]);
    }

    /// Skip GPIO and accept two selected vias on the same +5V net.
    #[test]
    fn high_current_readiness_allows_low_speed_or_redundant_via_nets() {
        let board = board_with_copper(vec![
            copper_line_on_layer(
                "GPIO1",
                CopperKind::Segment,
                "F.Cu",
                [0.0, 0.0],
                [1.0, 0.0],
                0.12,
            ),
            copper_line_on_layer(
                "GPIO1",
                CopperKind::Segment,
                "B.Cu",
                [2.0, 0.0],
                [3.0, 0.0],
                0.12,
            ),
            copper_line_on_layer(
                "+5V",
                CopperKind::Segment,
                "F.Cu",
                [0.0, 1.0],
                [1.0, 1.0],
                0.35,
            ),
            copper_line_on_layer(
                "+5V",
                CopperKind::Segment,
                "B.Cu",
                [2.0, 1.0],
                [3.0, 1.0],
                0.35,
            ),
            copper_disc("+5V", CopperKind::Via, [1.3, 1.0], 0.15),
            copper_disc("+5V", CopperKind::Via, [1.7, 1.0], 0.15),
        ]);

        assert!(high_current_readiness(&board, &[]).is_empty());
    }

    /// A power net seen on only one selected layer needs no transition review.
    #[test]
    fn high_current_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![
            copper_line_on_layer(
                "12V",
                CopperKind::Segment,
                "F.Cu",
                [0.0, 0.0],
                [1.0, 0.0],
                0.35,
            ),
            copper_line_on_layer(
                "12V",
                CopperKind::Segment,
                "B.Cu",
                [2.0, 0.0],
                [3.0, 0.0],
                0.35,
            ),
        ]);

        assert!(high_current_readiness(&board, &["F.Cu".to_string()]).is_empty());
        assert_eq!(
            high_current_readiness(&board, &["F.Cu".to_string(), "B.Cu".to_string()]).len(),
            1
        );
    }

    /// Group separated bus via markers under a single pitch warning.
    #[test]
    fn power_via_array_readiness_reports_isolated_power_vias() {
        let board = board_with_copper(vec![
            copper_disc("VBUS", CopperKind::Via, [0.0, 0.0], 0.12),
            copper_disc("VBUS", CopperKind::Via, [2.0, 0.0], 0.12),
        ]);

        let violations = power_via_array_readiness(&board, &[], &crate::scalar::scalar("0.50"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "power-via-array-readiness");
        assert_eq!(violations[0].locations.len(), 2);
    }

    /// Accept a close power cluster and skip unrelated signal vias.
    #[test]
    fn power_via_array_readiness_allows_clustered_or_low_current_vias() {
        let board = board_with_copper(vec![
            copper_disc("VBUS", CopperKind::Via, [0.0, 0.0], 0.12),
            copper_disc("VBUS", CopperKind::Via, [0.30, 0.0], 0.12),
            copper_disc("GPIO1", CopperKind::Via, [2.0, 0.0], 0.12),
            copper_disc("GPIO1", CopperKind::Via, [4.0, 0.0], 0.12),
        ]);

        assert!(power_via_array_readiness(&board, &[], &crate::scalar::scalar("0.50")).is_empty());
    }

    /// Limit the 12 V via group to the requested layers.
    #[test]
    fn power_via_array_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![
            copper_disc_on_layer("12V", CopperKind::Via, "B.Cu", [0.0, 0.0], 0.12),
            copper_disc_on_layer("12V", CopperKind::Via, "B.Cu", [2.0, 0.0], 0.12),
        ]);

        assert!(
            power_via_array_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.50")
            )
            .is_empty()
        );
        assert_eq!(
            power_via_array_readiness(
                &board,
                &["B.Cu".to_string()],
                &crate::scalar::scalar("0.50")
            )
            .len(),
            1
        );
    }

    /// Retain all two thousand isolated markers in one bounded-time review.
    #[test]
    fn power_via_array_readiness_culls_sparse_via_fields() {
        let mut copper = Vec::new();
        for index in 0..2_000 {
            copper.push(copper_disc(
                "VBUS",
                CopperKind::Via,
                [index as f64 * 2.0, 0.0],
                0.12,
            ));
        }
        let board = board_with_copper(copper);
        let start = Instant::now();

        let violations = power_via_array_readiness(&board, &[], &crate::scalar::scalar("0.50"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].locations.len(), 2_000);
        assert!(
            start.elapsed().as_secs_f64() < 2.0,
            "power via isolation should use indexed nearest-neighbor lookup"
        );
    }

    /// Require a thermal via warning when a VBUS plane has only one of the two requested vias.
    #[test]
    fn thermal_via_readiness_reports_power_zone_with_too_few_vias() {
        let board = board_with_copper(vec![
            copper_rect("VBUS", CopperKind::Zone, "F.Cu", -1.0, -1.0, 1.0, 1.0),
            copper_disc("VBUS", CopperKind::Via, [0.0, 0.0], 0.12),
        ]);

        let violations = thermal_via_readiness(&board, &[], 2, &crate::scalar::scalar("0.10"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "thermal-via-readiness");
    }

    /// Leave an ordinary signal zone and a VBUS zone with two matching vias clear.
    #[test]
    fn thermal_via_readiness_allows_low_current_or_sufficient_vias() {
        let board = board_with_copper(vec![
            copper_rect("SIG", CopperKind::Zone, "F.Cu", -1.0, -1.0, 1.0, 1.0),
            copper_rect("VBUS", CopperKind::Zone, "F.Cu", 2.0, 2.0, 4.0, 4.0),
            copper_disc("VBUS", CopperKind::Via, [2.5, 2.5], 0.12),
            copper_disc("VBUS", CopperKind::Via, [3.5, 3.5], 0.12),
        ]);

        assert!(thermal_via_readiness(&board, &[], 2, &crate::scalar::scalar("0.10")).is_empty());
    }

    /// Apply the two-via minimum to the unstitched 12V zone only on its selected back layer.
    #[test]
    fn thermal_via_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![copper_rect(
            "12V",
            CopperKind::Zone,
            "B.Cu",
            -1.0,
            -1.0,
            1.0,
            1.0,
        )]);

        assert!(
            thermal_via_readiness(
                &board,
                &["F.Cu".to_string()],
                2,
                &crate::scalar::scalar("0.10")
            )
            .is_empty()
        );
        assert_eq!(
            thermal_via_readiness(
                &board,
                &["B.Cu".to_string()],
                2,
                &crate::scalar::scalar("0.10")
            )
            .len(),
            1
        );
    }

    /// A VBUS trace does not itself establish a same-net zone.
    #[test]
    fn power_plane_readiness_reports_power_net_without_zone() {
        let board = board_with_copper(vec![copper_line(
            "VBUS",
            CopperKind::Segment,
            [0.0, 0.0],
            [1.0, 0.0],
            0.25,
        )]);

        let violations = power_plane_readiness(&board, &[]);

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "power-plane-readiness");
    }

    /// Ignore GPIO and recognize the zone on the supply net.
    #[test]
    fn power_plane_readiness_allows_same_net_zone_or_low_current_net() {
        let board = board_with_copper(vec![
            copper_line("GPIO1", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.12),
            copper_rect("VDD_3V3", CopperKind::Zone, "F.Cu", -1.0, -1.0, 2.0, 1.0),
        ]);

        assert!(power_plane_readiness(&board, &[]).is_empty());
    }

    /// Only a selected 12V segment contributes to the missing-zone warning.
    #[test]
    fn power_plane_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![copper_line_on_layer(
            "12V",
            CopperKind::Segment,
            "B.Cu",
            [0.0, 0.0],
            [1.0, 0.0],
            0.25,
        )]);

        assert!(power_plane_readiness(&board, &["F.Cu".to_string()]).is_empty());
        assert_eq!(
            power_plane_readiness(&board, &["B.Cu".to_string()]).len(),
            1
        );
    }

    /// Find one missing supply zone within the time bound among 2,000 unrelated traces.
    #[test]
    fn power_plane_readiness_handles_large_sparse_power_fields() {
        let mut copper = (0..2_000)
            .map(|index| {
                let x = index as f64 * 2.0;
                copper_line("GPIO1", CopperKind::Segment, [x, 0.0], [x + 1.0, 0.0], 0.12)
            })
            .collect::<Vec<_>>();
        copper.push(copper_line(
            "VBUS",
            CopperKind::Segment,
            [0.0, 2.0],
            [1.0, 2.0],
            0.25,
        ));
        let board = board_with_copper(copper);

        let started = std::time::Instant::now();
        let violations = power_plane_readiness(&board, &[]);

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "power-plane readiness should stay linear over sparse low-current fields"
        );
    }

    /// A narrow VBUS trace qualifies for the preferred power-width warning.
    #[test]
    fn high_current_neck_readiness_reports_narrow_power_copper() {
        let board = board_with_copper(vec![copper_line(
            "VBUS",
            CopperKind::Segment,
            [0.0, 0.0],
            [1.0, 0.0],
            0.18,
        )]);

        let violations = high_current_neck_readiness(&board, &[], &crate::scalar::scalar("0.30"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "high-current-neck-readiness");
    }

    /// Exclude a narrow GPIO trace by name and a VBUS trace by width.
    #[test]
    fn high_current_neck_readiness_allows_low_current_or_wide_power_copper() {
        let board = board_with_copper(vec![
            copper_line("GPIO1", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.12),
            copper_line("VBUS", CopperKind::Segment, [0.0, 1.0], [1.0, 1.0], 0.35),
        ]);

        assert!(
            high_current_neck_readiness(&board, &[], &crate::scalar::scalar("0.30")).is_empty()
        );
    }

    /// Apply the layer filter before warning about narrow 12V copper.
    #[test]
    fn high_current_neck_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![copper_line_on_layer(
            "12V",
            CopperKind::Segment,
            "B.Cu",
            [0.0, 0.0],
            [1.0, 0.0],
            0.18,
        )]);

        assert!(
            high_current_neck_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.30")
            )
            .is_empty()
        );
        assert_eq!(
            high_current_neck_readiness(
                &board,
                &["B.Cu".to_string()],
                &crate::scalar::scalar("0.30")
            )
            .len(),
            1
        );
    }

    /// Find the lone narrow VBUS stroke among 2,000 GPIO traces within two seconds.
    #[test]
    fn high_current_neck_readiness_handles_large_sparse_power_fields() {
        let mut copper = (0..2_000)
            .map(|index| {
                let x = index as f64 * 2.0;
                copper_line("GPIO1", CopperKind::Segment, [x, 0.0], [x + 1.0, 0.0], 0.12)
            })
            .collect::<Vec<_>>();
        copper.push(copper_line(
            "VBUS",
            CopperKind::Segment,
            [0.0, 2.0],
            [1.0, 2.0],
            0.18,
        ));
        let board = board_with_copper(copper);

        let started = std::time::Instant::now();
        let violations = high_current_neck_readiness(&board, &[], &crate::scalar::scalar("0.30"));

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "high-current neck readiness should stay linear over sparse low-current fields"
        );
    }

    /// Flag the GPIO trace within the 0.30 clearance of a trace named HV_400V.
    #[test]
    fn voltage_clearance_readiness_reports_likely_high_voltage_proximity() {
        let board = board_with_copper(vec![
            copper_line("HV_400V", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.1),
            copper_line("GPIO1", CopperKind::Segment, [0.0, 0.35], [1.0, 0.35], 0.1),
        ]);

        let violations = voltage_clearance_readiness(
            &board,
            &crate::scalar::scalar("0.30"),
            &[],
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "voltage-clearance-readiness");
    }

    /// Allow tightly spaced ordinary GPIO traces and a more widely separated mains and ground
    /// pair.
    #[test]
    fn voltage_clearance_readiness_allows_low_voltage_or_distant_nets() {
        let board = board_with_copper(vec![
            copper_line("GPIO1", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.1),
            copper_line("GPIO2", CopperKind::Segment, [0.0, 0.12], [1.0, 0.12], 0.1),
            copper_line("MAINS_L", CopperKind::Segment, [0.0, 2.0], [1.0, 2.0], 0.1),
            copper_line("GND", CopperKind::Segment, [0.0, 2.6], [1.0, 2.6], 0.1),
        ]);

        assert!(
            voltage_clearance_readiness(
                &board,
                &crate::scalar::scalar("0.30"),
                &[],
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
    }

    /// Report the tight 48V and ground pair only when the back layer is included.
    #[test]
    fn voltage_clearance_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![
            copper_line_on_layer(
                "48V",
                CopperKind::Segment,
                "B.Cu",
                [0.0, 0.0],
                [1.0, 0.0],
                0.1,
            ),
            copper_line_on_layer(
                "GND",
                CopperKind::Segment,
                "B.Cu",
                [0.0, 0.35],
                [1.0, 0.35],
                0.1,
            ),
        ]);

        assert!(
            voltage_clearance_readiness(
                &board,
                &crate::scalar::scalar("0.30"),
                &["F.Cu".to_string()],
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
        assert_eq!(
            voltage_clearance_readiness(
                &board,
                &crate::scalar::scalar("0.30"),
                &["B.Cu".to_string()],
                &crate::scalar::scalar("1.0e-9")
            )
            .len(),
            1
        );
    }

    /// Flag the RF antenna trace running close to a motor PWM signal.
    #[test]
    fn sensitive_net_spacing_readiness_reports_sensitive_near_noisy_net() {
        let board = board_with_copper(vec![
            copper_line("RF_ANT", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.1),
            copper_line(
                "MOTOR_PWM",
                CopperKind::Segment,
                [0.0, 0.35],
                [1.0, 0.35],
                0.1,
            ),
        ]);

        let violations = sensitive_net_spacing_readiness(
            &board,
            &crate::scalar::scalar("0.30"),
            &[],
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "sensitive-net-spacing-readiness");
    }

    /// Ignore the close GPIO neighbor of an antenna and the distant switching node beside a
    /// microphone input.
    #[test]
    fn sensitive_net_spacing_readiness_allows_distant_or_non_noisy_neighbors() {
        let board = board_with_copper(vec![
            copper_line("RF_ANT", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.1),
            copper_line("GPIO1", CopperKind::Segment, [0.0, 0.12], [1.0, 0.12], 0.1),
            copper_line("MIC_IN", CopperKind::Segment, [0.0, 2.0], [1.0, 2.0], 0.1),
            copper_line("SW_NODE", CopperKind::Segment, [0.0, 2.6], [1.0, 2.6], 0.1),
        ]);

        assert!(
            sensitive_net_spacing_readiness(
                &board,
                &crate::scalar::scalar("0.30"),
                &[],
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
    }

    /// Require a warning for the nearby ADC and clock traces only on the selected back layer.
    #[test]
    fn sensitive_net_spacing_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![
            copper_line_on_layer(
                "ADC_IN",
                CopperKind::Segment,
                "B.Cu",
                [0.0, 0.0],
                [1.0, 0.0],
                0.1,
            ),
            copper_line_on_layer(
                "CLK_OUT",
                CopperKind::Segment,
                "B.Cu",
                [0.0, 0.35],
                [1.0, 0.35],
                0.1,
            ),
        ]);

        assert!(
            sensitive_net_spacing_readiness(
                &board,
                &crate::scalar::scalar("0.30"),
                &["F.Cu".to_string()],
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
        assert_eq!(
            sensitive_net_spacing_readiness(
                &board,
                &crate::scalar::scalar("0.30"),
                &["B.Cu".to_string()],
                &crate::scalar::scalar("1.0e-9")
            )
            .len(),
            1
        );
    }

    /// An isolated ADC input lacks ground copper within the requested return distance.
    #[test]
    fn sensitive_return_readiness_reports_missing_same_layer_ground_guard() {
        let board = board_with_copper(vec![copper_line(
            "ADC_IN",
            CopperKind::Segment,
            [0.0, 0.0],
            [1.0, 0.0],
            0.10,
        )]);

        let violations = sensitive_return_readiness(&board, &[], &crate::scalar::scalar("0.30"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "sensitive-return-readiness");
    }

    /// Accept the ground trace beside the ADC input and ignore the isolated ordinary GPIO
    /// signal.
    #[test]
    fn sensitive_return_readiness_allows_nearby_ground_or_low_sensitivity() {
        let board = board_with_copper(vec![
            copper_line("ADC_IN", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.10),
            copper_line("GND", CopperKind::Segment, [0.0, 0.20], [1.0, 0.20], 0.10),
            copper_line("GPIO1", CopperKind::Segment, [2.0, 0.0], [3.0, 0.0], 0.10),
        ]);

        assert!(sensitive_return_readiness(&board, &[], &crate::scalar::scalar("0.30")).is_empty());
    }

    /// Restrict the missing ground guard warning to the layer carrying the microphone input.
    #[test]
    fn sensitive_return_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![copper_line_on_layer(
            "MIC_IN",
            CopperKind::Segment,
            "B.Cu",
            [0.0, 0.0],
            [1.0, 0.0],
            0.10,
        )]);

        assert!(
            sensitive_return_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.30")
            )
            .is_empty()
        );
        assert_eq!(
            sensitive_return_readiness(
                &board,
                &["B.Cu".to_string()],
                &crate::scalar::scalar("0.30")
            )
            .len(),
            1
        );
    }

    /// Flag the GPIO trace inside the antenna's 0.60 keepout.
    #[test]
    fn rf_keepout_readiness_reports_antenna_near_non_ground_copper() {
        let board = board_with_copper(vec![
            copper_line("RF_ANT", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.10),
            copper_line("GPIO1", CopperKind::Segment, [0.0, 0.50], [1.0, 0.50], 0.10),
        ]);

        let violations = rf_keepout_readiness(
            &board,
            &crate::scalar::scalar("0.60"),
            &[],
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "rf-keepout-readiness");
    }

    /// Allow nearby ground and a GPIO trace beyond the antenna keepout.
    #[test]
    fn rf_keepout_readiness_allows_ground_or_distant_copper() {
        let board = board_with_copper(vec![
            copper_line("RF_ANT", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.10),
            copper_line("GND", CopperKind::Segment, [0.0, 0.20], [1.0, 0.20], 0.10),
            copper_line("GPIO1", CopperKind::Segment, [0.0, 2.0], [1.0, 2.0], 0.10),
        ]);

        assert!(
            rf_keepout_readiness(
                &board,
                &crate::scalar::scalar("0.60"),
                &[],
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
    }

    /// Report the Wi-Fi antenna and GPIO conflict only when back copper is selected.
    #[test]
    fn rf_keepout_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![
            copper_line_on_layer(
                "WIFI_ANT",
                CopperKind::Segment,
                "B.Cu",
                [0.0, 0.0],
                [1.0, 0.0],
                0.10,
            ),
            copper_line_on_layer(
                "GPIO1",
                CopperKind::Segment,
                "B.Cu",
                [0.0, 0.50],
                [1.0, 0.50],
                0.10,
            ),
        ]);

        assert!(
            rf_keepout_readiness(
                &board,
                &crate::scalar::scalar("0.60"),
                &["F.Cu".to_string()],
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
        assert_eq!(
            rf_keepout_readiness(
                &board,
                &crate::scalar::scalar("0.60"),
                &["B.Cu".to_string()],
                &crate::scalar::scalar("1.0e-9")
            )
            .len(),
            1
        );
    }

    /// Require a via fence warning when an antenna trace has no neighboring ground via.
    #[test]
    fn rf_via_fence_readiness_reports_rf_copper_without_nearby_ground_via() {
        let board = board_with_copper(vec![copper_line(
            "RF_ANT",
            CopperKind::Segment,
            [0.0, 0.0],
            [1.0, 0.0],
            0.10,
        )]);

        let violations = rf_via_fence_readiness(&board, &[], &crate::scalar::scalar("0.60"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "rf-via-fence-readiness");
    }

    /// Accept a ground via beside the antenna and leave a separate GPIO trace unguarded.
    #[test]
    fn rf_via_fence_readiness_allows_nearby_ground_via_or_non_rf_copper() {
        let board = board_with_copper(vec![
            copper_line("RF_ANT", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.10),
            copper_disc("GND", CopperKind::Via, [0.2, 0.2], 0.12),
            copper_line("GPIO1", CopperKind::Segment, [3.0, 0.0], [4.0, 0.0], 0.10),
        ]);

        assert!(rf_via_fence_readiness(&board, &[], &crate::scalar::scalar("0.60")).is_empty());
    }

    /// Apply the missing via fence check to the RF feed only when its back layer is selected.
    #[test]
    fn rf_via_fence_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![copper_line_on_layer(
            "RF_FEED",
            CopperKind::Segment,
            "B.Cu",
            [0.0, 0.0],
            [1.0, 0.0],
            0.10,
        )]);

        assert!(
            rf_via_fence_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.60")
            )
            .is_empty()
        );
        assert_eq!(
            rf_via_fence_readiness(
                &board,
                &["B.Cu".to_string()],
                &crate::scalar::scalar("0.60")
            )
            .len(),
            1
        );
    }

    /// Require a ground via near a shield segment.
    #[test]
    fn chassis_stitching_readiness_reports_shield_without_ground_via() {
        let board = board_with_copper(vec![copper_line(
            "USB_SHIELD",
            CopperKind::Segment,
            [0.0, 0.0],
            [1.0, 0.0],
            0.20,
        )]);

        let violations = chassis_stitching_readiness(&board, &[], &crate::scalar::scalar("0.50"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "chassis-stitching-readiness");
    }

    /// Accept nearby grounding and skip ordinary signal copper.
    #[test]
    fn chassis_stitching_readiness_allows_nearby_ground_via_or_signal_net() {
        let board = board_with_copper(vec![
            copper_line(
                "USB_SHIELD",
                CopperKind::Segment,
                [0.0, 0.0],
                [1.0, 0.0],
                0.20,
            ),
            copper_disc("GND", CopperKind::Via, [0.30, 0.0], 0.12),
            copper_line("GPIO1", CopperKind::Segment, [2.0, 0.0], [3.0, 0.0], 0.10),
        ]);

        assert!(
            chassis_stitching_readiness(&board, &[], &crate::scalar::scalar("0.50")).is_empty()
        );
    }

    /// Distinguish a closed half-unit radius from one a millionth smaller.
    #[test]
    fn chassis_stitching_readiness_accepts_retained_kicad_grid_for_point_radius() {
        let board = board_with_copper(vec![
            copper_disc("USB_SHIELD", CopperKind::Via, [0.0, 0.0], 0.20),
            copper_disc("GND", CopperKind::Via, [0.0, 0.50], 0.12),
        ]);
        let grid = SourceGridFacts::primitive_float_edge(SourceUnit::KiCadMillimeter);

        assert!(
            chassis_stitching_readiness_with_grid(
                &board,
                &[],
                &crate::scalar::scalar("0.50"),
                grid,
            )
            .is_empty()
        );
        assert_eq!(
            chassis_stitching_readiness_with_grid(
                &board,
                &[],
                &crate::scalar::scalar("0.499999"),
                grid,
            )
            .len(),
            1,
            "exact squared-distance comparison must keep the radius boundary strict"
        );
    }

    /// Report back-layer chassis copper only under a matching selection.
    #[test]
    fn chassis_stitching_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![copper_line_on_layer(
            "CHASSIS",
            CopperKind::Segment,
            "B.Cu",
            [0.0, 0.0],
            [1.0, 0.0],
            0.20,
        )]);

        assert!(
            chassis_stitching_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.50"),
            )
            .is_empty()
        );
        assert_eq!(
            chassis_stitching_readiness(
                &board,
                &["B.Cu".to_string()],
                &crate::scalar::scalar("0.50"),
            )
            .len(),
            1
        );
    }

    /// Keep the missing chassis stitch among two thousand distant vias.
    #[test]
    fn chassis_stitching_readiness_culls_sparse_ground_vias() {
        let board = board_with_copper(
            (0..2_000)
                .map(|index| {
                    copper_disc(
                        "GND",
                        CopperKind::Via,
                        [100.0 + index as f64 * 2.0, 50.0],
                        0.10,
                    )
                })
                .chain([copper_line(
                    "USB_SHIELD",
                    CopperKind::Segment,
                    [0.0, 0.0],
                    [1.0, 0.0],
                    0.20,
                )])
                .collect(),
        );

        let start = Instant::now();
        let violations = chassis_stitching_readiness(&board, &[], &crate::scalar::scalar("0.50"));

        assert_eq!(violations.len(), 1);
        assert!(
            start.elapsed().as_secs_f64() < 2.0,
            "chassis stitching should index sparse ground-via fields"
        );
    }

    /// Place a faulty contact marker between two finite features far
    /// from the outline. Only the requested kind should participate.
    fn finger_markers(kind: CopperKind) -> BoardModel {
        let mut board = board_with_outline(square(0., 0., 20., 20.));
        board.copper = [4., 8., 12.]
            .into_iter()
            .map(|x| copper_rect("EDGE_A", kind, "F.Cu", x, 9., x + 1., 10.))
            .collect();
        board.copper[1].location[0] = crate::scalar::scalar("1e400");
        board
    }

    /// Each independent contact must retain its own marker or its
    /// projection failure, in the original feature order.
    fn check_finger_markers(rows: Vec<crate::Violation>, check: &str) {
        assert_eq!(rows.len(), 3, "{rows:?}");
        assert_eq!(rows[0].check, check);
        assert_eq!(rows[0].locations, [[4.5, 9.5]]);
        assert_eq!(rows[1].check, "geometry-uncertainty");
        assert_eq!(rows[1].layers, ["F.Cu"]);
        assert!(rows[1].locations.is_empty());
        assert_eq!(rows[2].check, check);
        assert_eq!(rows[2].locations, [[12.5, 9.5]]);
    }

    /// Preserve the two via warnings around an unrepresentable marker.
    #[test]
    fn gold_finger_readiness_keeps_other_vias() {
        let board = finger_markers(CopperKind::Via);
        check_finger_markers(gold_finger_readiness(&board, &[]), "gold-finger-readiness");
    }

    /// An unavailable report point blocks only its own placement warning.
    #[test]
    fn gold_finger_edge_readiness_keeps_other_pads() {
        let board = finger_markers(CopperKind::Pad);
        check_finger_markers(
            gold_finger_edge_readiness(&board, &[], &1.into()),
            "gold-finger-edge-readiness",
        );
    }

    /// A board-wide denial before the drill search prevents even an
    /// apparently clean report when no supplied hole needs inspection.
    #[test]
    fn gold_finger_drill_keepout_readiness_rejects_denied_search() {
        let board = finger_markers(CopperKind::Pad);
        let review = || gold_finger_drill_keepout_readiness(&board, &[], &[], &1.into(), &0.into());
        assert!(review().is_empty());
        let denied = hypercurve::evaluate_with_budget(
            crate::PREDICATE_POLICY,
            hypercurve::WorkBudget::ZERO,
            || {
                crate::test_support::deny_refinement();
                let rows = review();
                assert_eq!(rows.len(), 1);
                assert_eq!(rows[0].check, "geometry-uncertainty");
                assert!(rows[0].message.as_ref().unwrap().contains("budget"));
            },
        );
        assert!(denied.result.is_err());
        assert!(review().is_empty());
    }

    /// Flag the via carrying the gold-contact name.
    #[test]
    fn gold_finger_readiness_reports_via_on_likely_finger_net() {
        let board = board_with_copper(vec![copper_disc(
            "GOLD_FINGER_1",
            CopperKind::Via,
            [0.0, 0.0],
            0.12,
        )]);

        let violations = gold_finger_readiness(&board, &[]);

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "gold-finger-readiness");
    }

    /// Exclude an ordinary signal via and a contact pad from via review.
    #[test]
    fn gold_finger_readiness_allows_non_finger_vias_or_finger_pads() {
        let board = board_with_copper(vec![
            copper_disc("SIG", CopperKind::Via, [0.0, 0.0], 0.12),
            copper_disc("GOLD_FINGER_1", CopperKind::Pad, [1.0, 0.0], 0.20),
        ]);

        assert!(gold_finger_readiness(&board, &[]).is_empty());
    }

    /// Include the back-layer EDGE via only when its layer is selected.
    #[test]
    fn gold_finger_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![copper_disc_on_layer(
            "EDGE_CONN_1",
            CopperKind::Via,
            "B.Cu",
            [0.0, 0.0],
            0.12,
        )]);

        assert!(gold_finger_readiness(&board, &["F.Cu".to_string()]).is_empty());
        assert_eq!(
            gold_finger_readiness(&board, &["B.Cu".to_string()]).len(),
            1
        );
    }

    /// Locate one inferred contact via among 2,000 ordinary vias within the time bound.
    #[test]
    fn gold_finger_readiness_handles_large_sparse_non_finger_fields() {
        let mut copper = (0..2_000)
            .map(|index| {
                copper_disc(
                    "SIG",
                    CopperKind::Via,
                    [100.0 + index as f64 * 2.0, 50.0],
                    0.10,
                )
            })
            .collect::<Vec<_>>();
        copper.push(copper_disc(
            "EDGE_CONN_1",
            CopperKind::Via,
            [0.0, 0.0],
            0.12,
        ));
        let board = board_with_copper(copper);

        let started = Instant::now();
        let violations = gold_finger_readiness(&board, &[]);

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "gold-finger via-intent review should stay linear over sparse non-finger fields"
        );
    }

    /// Request bevel review for a pad five millimeters from the edge with a one-millimeter limit.
    #[test]
    fn gold_finger_edge_readiness_reports_finger_copper_away_from_edge() {
        let mut board = board_with_outline(square(0.0, 0.0, 20.0, 20.0));
        board.copper = vec![copper_rect(
            "GOLD_FINGER_1",
            CopperKind::Pad,
            "F.Cu",
            5.0,
            9.0,
            6.0,
            10.0,
        )];

        let violations = gold_finger_edge_readiness(&board, &[], &crate::scalar::scalar("1.0"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "gold-finger-edge-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("bevel intent"))
        );
    }

    /// Accept a pad near the edge and skip placement review without an outline.
    #[test]
    fn gold_finger_edge_readiness_accepts_edge_fingers_or_missing_outline() {
        let mut board = board_with_outline(square(0.0, 0.0, 20.0, 20.0));
        board.copper = vec![copper_rect(
            "GOLD_FINGER_1",
            CopperKind::Pad,
            "F.Cu",
            0.2,
            9.0,
            0.8,
            10.0,
        )];
        let no_outline = board_with_copper(vec![copper_rect(
            "GOLD_FINGER_2",
            CopperKind::Pad,
            "F.Cu",
            5.0,
            9.0,
            6.0,
            10.0,
        )]);

        assert!(gold_finger_edge_readiness(&board, &[], &crate::scalar::scalar("1.0")).is_empty());
        assert!(
            gold_finger_edge_readiness(&no_outline, &[], &crate::scalar::scalar("1.0")).is_empty()
        );
    }

    /// Find the interior contact among 2,000 unrelated features within the time bound.
    #[test]
    fn gold_finger_edge_readiness_handles_sparse_non_finger_fields() {
        let mut board = board_with_outline(square(0.0, 0.0, 20.0, 20.0));
        board.copper = (0..2_000)
            .map(|index| {
                let x = 2.0 + (index % 100) as f64 * 0.10;
                let y = 2.0 + (index / 100) as f64 * 0.10;
                copper_rect("SIG", CopperKind::Pad, "F.Cu", x, y, x + 0.04, y + 0.04)
            })
            .chain([copper_rect(
                "GOLD_FINGER_1",
                CopperKind::Pad,
                "F.Cu",
                9.0,
                9.0,
                10.0,
                10.0,
            )])
            .collect();

        let started = Instant::now();
        let violations = gold_finger_edge_readiness(&board, &[], &crate::scalar::scalar("1.0"));

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "gold-finger edge review should stay linear over sparse non-finger fields"
        );
    }

    /// Report the 0.05 mm pad gap below the 0.1 mm spacing requirement.
    #[test]
    fn gold_finger_spacing_readiness_reports_tight_finger_pitch() {
        let board = board_with_copper(vec![
            copper_rect("GOLD_FINGER_1", CopperKind::Pad, "F.Cu", 0.0, 0.0, 0.5, 2.0),
            copper_rect(
                "GOLD_FINGER_2",
                CopperKind::Pad,
                "F.Cu",
                0.55,
                0.0,
                1.0,
                2.0,
            ),
        ]);

        let violations = gold_finger_spacing_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.10"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "gold-finger-spacing-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("contact pitch"))
        );
    }

    /// Exclude close same-net contacts and sufficiently separated distinct nets.
    #[test]
    fn gold_finger_spacing_readiness_allows_distant_or_same_net_fingers() {
        let board = board_with_copper(vec![
            copper_rect("GOLD_FINGER_1", CopperKind::Pad, "F.Cu", 0.0, 0.0, 0.5, 2.0),
            copper_rect(
                "GOLD_FINGER_1",
                CopperKind::Pad,
                "F.Cu",
                0.55,
                0.0,
                1.0,
                2.0,
            ),
            copper_rect("GOLD_FINGER_2", CopperKind::Pad, "F.Cu", 2.0, 0.0, 2.5, 2.0),
        ]);

        assert!(
            gold_finger_spacing_readiness(
                &board,
                &[],
                &crate::scalar::scalar("0.10"),
                &crate::scalar::scalar("1.0e-9"),
            )
            .is_empty()
        );
    }

    /// Retain the close pair among 2,000 distant pads within the time bound.
    #[test]
    fn gold_finger_spacing_readiness_culls_sparse_finger_fields() {
        let mut copper = (0..2_000)
            .map(|index| {
                copper_rect(
                    &format!("GOLD_FINGER_{index}"),
                    CopperKind::Pad,
                    "F.Cu",
                    100.0 + index as f64 * 5.0,
                    0.0,
                    100.5 + index as f64 * 5.0,
                    2.0,
                )
            })
            .collect::<Vec<_>>();
        copper.push(copper_rect(
            "GOLD_FINGER_A",
            CopperKind::Pad,
            "F.Cu",
            0.0,
            0.0,
            0.5,
            2.0,
        ));
        copper.push(copper_rect(
            "GOLD_FINGER_B",
            CopperKind::Pad,
            "F.Cu",
            0.55,
            0.0,
            1.0,
            2.0,
        ));
        let board = board_with_copper(copper);

        let started = std::time::Instant::now();
        let violations = gold_finger_spacing_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.10"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "gold-finger spacing should cull sparse card-edge contacts before exact CSG"
        );
    }

    /// A 0.6 mm sidecar bore and its keepout reach the pad from outside it.
    #[test]
    fn gold_finger_drill_keepout_readiness_reports_nearby_drills() {
        let board = board_with_copper(vec![copper_rect(
            "EDGE_CONN_1",
            CopperKind::Pad,
            "F.Cu",
            0.0,
            0.0,
            1.0,
            2.0,
        )]);
        let sidecar_drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(1.3),
                crate::geometry::exact_real(1.0),
            ],
            diameter: crate::scalar::scalar("0.6"),
            net: None,
            plated: false,
        }];

        let violations = gold_finger_drill_keepout_readiness(
            &board,
            &sidecar_drills,
            &[],
            &crate::scalar::scalar("0.2"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "gold-finger-drill-keepout-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("no-drill finger plating"))
        );
    }

    /// Leave the remote sidecar drill clear of the inferred contact.
    #[test]
    fn gold_finger_drill_keepout_readiness_accepts_distant_drills() {
        let board = board_with_copper(vec![copper_rect(
            "EDGE_CONN_1",
            CopperKind::Pad,
            "F.Cu",
            0.0,
            0.0,
            1.0,
            2.0,
        )]);
        let sidecar_drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(4.0),
                crate::geometry::exact_real(1.0),
            ],
            diameter: crate::scalar::scalar("0.6"),
            net: None,
            plated: false,
        }];

        assert!(
            gold_finger_drill_keepout_readiness(
                &board,
                &sidecar_drills,
                &[],
                &crate::scalar::scalar("0.2"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
    }

    /// Find the drill hit among 2,000 remote contacts within the time bound.
    #[test]
    fn gold_finger_drill_keepout_readiness_culls_sparse_finger_fields() {
        let copper = (0..2_000)
            .map(|index| {
                copper_rect(
                    &format!("GOLD_FINGER_{index}"),
                    CopperKind::Pad,
                    "F.Cu",
                    100.0 + index as f64 * 5.0,
                    0.0,
                    100.5 + index as f64 * 5.0,
                    2.0,
                )
            })
            .chain([copper_rect(
                "GOLD_FINGER_NEAR",
                CopperKind::Pad,
                "F.Cu",
                0.0,
                0.0,
                1.0,
                2.0,
            )])
            .collect::<Vec<_>>();
        let board = board_with_copper(copper);
        let sidecar_drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(1.25),
                crate::geometry::exact_real(1.0),
            ],
            diameter: crate::scalar::scalar("0.6"),
            net: None,
            plated: false,
        }];

        let started = std::time::Instant::now();
        let violations = gold_finger_drill_keepout_readiness(
            &board,
            &sidecar_drills,
            &[],
            &crate::scalar::scalar("0.4"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "gold-finger drill keepout should cull sparse finger fields before native contact review"
        );
    }

    /// Require one depanelization warning among a near-edge component pad, card contact and
    /// unassigned pad.
    #[test]
    fn component_edge_clearance_readiness_reports_close_component_pads() {
        let mut board = board_with_outline(square(0.0, 0.0, 20.0, 20.0));
        board.copper = vec![
            copper_disc("U1_IO", CopperKind::Pad, [0.7, 10.0], 0.4),
            copper_disc("CARD_EDGE_1", CopperKind::Pad, [0.2, 2.0], 0.4),
            unnetted_copper_disc_on_layer("F.Cu", [0.8, 5.0], 0.4),
        ];

        let violations =
            component_edge_clearance_readiness(&board, &[], &crate::scalar::scalar("0.5"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "component-edge-clearance-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("depanelization"))
        );
    }

    /// Restrict review to the inset front pad when the back pad would fail the edge limit.
    #[test]
    fn component_edge_clearance_readiness_allows_inset_or_selected_out_pads() {
        let mut board = board_with_outline(square(0.0, 0.0, 20.0, 20.0));
        board.copper = vec![
            copper_disc_on_layer("U1_IO", CopperKind::Pad, "B.Cu", [0.7, 10.0], 0.4),
            copper_disc_on_layer("U2_IO", CopperKind::Pad, "F.Cu", [10.0, 10.0], 0.4),
        ];

        assert!(
            component_edge_clearance_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.5")
            )
            .is_empty()
        );
    }

    /// Retain a single front warning among 2,000 interior pads and one close to the edge
    /// within two seconds.
    #[test]
    fn component_edge_clearance_readiness_culls_sparse_rectangular_boards() {
        let mut board = board_with_outline(square(0.0, 0.0, 200.0, 200.0));
        board.copper = (0..2_000)
            .map(|index| {
                copper_disc(
                    &format!("U{index}_IO"),
                    CopperKind::Pad,
                    [
                        20.0 + (index % 80) as f64 * 2.0,
                        20.0 + (index / 80) as f64 * 2.0,
                    ],
                    0.50,
                )
            })
            .collect();
        board
            .copper
            .push(copper_disc("U_NEAR", CopperKind::Pad, [0.65, 100.0], 0.30));

        let started = std::time::Instant::now();
        let violations =
            component_edge_clearance_readiness(&board, &[], &crate::scalar::scalar("0.5"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].layers, vec!["F.Cu".to_string()]);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "component-edge clearance should reject interior rectangular-board pads before exact outline distance"
        );
    }

    /// A nonplated sidecar hole leaves too little room for a standoff beside the component
    /// pad.
    #[test]
    fn component_hole_clearance_readiness_reports_pads_near_mechanical_holes() {
        let board = board_with_copper(vec![copper_disc(
            "U1_IO",
            CopperKind::Pad,
            [1.0, 0.0],
            0.30,
        )]);
        let sidecar_drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.0),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("1.0"),
            net: None,
            plated: false,
        }];

        let violations = component_hole_clearance_readiness(
            &board,
            &sidecar_drills,
            &[],
            &crate::scalar::scalar("0.30"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "component-hole-clearance-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("standoff"))
        );
    }

    /// Allow a remote mechanical hole and a plated drill through its matching pad.
    #[test]
    fn component_hole_clearance_readiness_allows_distant_or_plated_holes() {
        let mut board = board_with_copper(vec![copper_disc(
            "U1_IO",
            CopperKind::Pad,
            [5.0, 0.0],
            0.30,
        )]);
        board.drills = vec![
            DrillFeature {
                location: [
                    crate::geometry::exact_real(0.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("1.0"),
                net: None,
                plated: false,
            },
            DrillFeature {
                location: [
                    crate::geometry::exact_real(5.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("1.0"),
                net: Some("U1_IO".to_string()),
                plated: true,
            },
        ];

        assert!(
            component_hole_clearance_readiness(
                &board,
                &[],
                &[],
                &crate::scalar::scalar("0.30"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
    }

    /// Require a rework access warning for the narrow gap between USB power and GPIO pads.
    #[test]
    fn connector_rework_clearance_readiness_reports_tight_neighboring_pads() {
        let board = board_with_copper(vec![
            copper_rect("USB_VBUS", CopperKind::Pad, "F.Cu", 0.0, 0.0, 1.0, 1.0),
            copper_rect("GPIO1", CopperKind::Pad, "F.Cu", 1.10, 0.0, 1.60, 1.0),
        ]);

        let violations = connector_rework_clearance_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.20"),
            &crate::scalar::scalar("0.40"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "connector-rework-clearance-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("rework access"))
        );
    }

    /// Allow the distant pairs and isolate the minimum connector size with a closer neighbor.
    #[test]
    fn connector_rework_clearance_readiness_allows_distant_or_small_pads() {
        let board = board_with_copper(vec![
            copper_rect("USB_VBUS", CopperKind::Pad, "F.Cu", 0.0, 0.0, 0.20, 0.20),
            copper_rect("GPIO1", CopperKind::Pad, "F.Cu", 1.10, 0.0, 1.60, 1.0),
            copper_rect("USB_D_P", CopperKind::Pad, "F.Cu", 5.0, 0.0, 6.0, 1.0),
            copper_rect("GPIO2", CopperKind::Pad, "F.Cu", 7.0, 0.0, 8.0, 1.0),
        ]);

        assert!(
            connector_rework_clearance_readiness(
                &board,
                &[],
                &crate::scalar::scalar("0.20"),
                &crate::scalar::scalar("0.40")
            )
            .is_empty()
        );

        // Move the neighbor inside the clearance, holding both pads fixed
        // while only the connector size threshold changes.
        let mut close = board;
        close.copper[1] = copper_rect("GPIO1", CopperKind::Pad, "F.Cu", 0.30, 0.0, 0.80, 1.0);
        let review = |minimum: &str| {
            connector_rework_clearance_readiness(
                &close,
                &[],
                &crate::scalar::scalar("0.20"),
                &crate::scalar::scalar(minimum),
            )
        };
        assert!(review("0.40").is_empty());
        let hits = review("0.10");
        assert_eq!(hits.len(), 1, "{hits:?}");
        assert_eq!(hits[0].check, "connector-rework-clearance-readiness");
    }

    /// Flag an exposed USB feature without a same-layer return.
    #[test]
    fn connector_return_path_readiness_reports_edge_rate_connector_without_ground_return() {
        let mut board = board_with_outline(square(0.0, 0.0, 20.0, 20.0));
        board.copper = vec![copper_rect(
            "USB_D_P",
            CopperKind::Pad,
            "F.Cu",
            0.4,
            8.0,
            1.0,
            8.6,
        )];

        let violations = connector_return_path_readiness(
            &board,
            &[],
            &crate::scalar::scalar("1.0"),
            &crate::scalar::scalar("2.0"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "connector-return-path-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("ground return"))
        );
    }

    /// Accept a nearby return and skip connectors beyond the edge search.
    #[test]
    fn connector_return_path_readiness_accepts_nearby_ground_or_inset_connector() {
        let mut board = board_with_outline(square(0.0, 0.0, 20.0, 20.0));
        board.copper = vec![
            copper_rect("USB_D_P", CopperKind::Pad, "F.Cu", 0.4, 8.0, 1.0, 8.6),
            copper_disc("GND", CopperKind::Via, [1.5, 8.3], 0.12),
            copper_rect("USB_D_N", CopperKind::Pad, "F.Cu", 5.0, 8.0, 5.6, 8.6),
        ];

        assert!(
            connector_return_path_readiness(
                &board,
                &[],
                &crate::scalar::scalar("1.0"),
                &crate::scalar::scalar("2.0")
            )
            .is_empty()
        );
    }

    /// Retain the connector warning among two thousand distant ground anchors.
    #[test]
    fn connector_return_path_readiness_culls_sparse_ground_fields() {
        let mut board = board_with_outline(square(0.0, 0.0, 20.0, 20.0));
        board.copper = vec![copper_rect(
            "USB_D_P",
            CopperKind::Pad,
            "F.Cu",
            0.4,
            8.0,
            1.0,
            8.6,
        )];
        for index in 0..2_000 {
            board.copper.push(copper_disc(
                "GND",
                CopperKind::Via,
                [100.0 + index as f64 * 2.0, 50.0],
                0.12,
            ));
        }
        let start = Instant::now();

        let violations = connector_return_path_readiness(
            &board,
            &[],
            &crate::scalar::scalar("1.0"),
            &crate::scalar::scalar("2.0"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            start.elapsed().as_secs_f64() < 2.0,
            "connector return-path lookup should index sparse ground fields"
        );
    }

    /// Report a supply feature with ground five units away under a unit radius.
    #[test]
    fn decoupling_proximity_readiness_reports_power_feature_without_ground_return() {
        let board = board_with_copper(vec![
            copper_disc("VDD_3V3", CopperKind::Pad, [0.0, 0.0], 0.3),
            copper_disc("GND", CopperKind::Pad, [5.0, 0.0], 0.3),
        ]);

        let violations = decoupling_proximity_readiness(&board, &[], &crate::scalar::scalar("1.0"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "decoupling-proximity-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("decoupling capacitor loop"))
        );
    }

    /// Respect same-layer proximity and selection when reviewing supply copper.
    #[test]
    fn decoupling_proximity_readiness_allows_nearby_ground_or_selected_out_layers() {
        let board = board_with_copper(vec![
            copper_disc("VDD_3V3", CopperKind::Pad, [0.0, 0.0], 0.3),
            copper_disc("GND", CopperKind::Pad, [0.8, 0.0], 0.3),
            copper_disc_on_layer("VBUS", CopperKind::Via, "B.Cu", [5.0, 0.0], 0.3),
            copper_disc_on_layer("GND", CopperKind::Via, "B.Cu", [5.8, 0.0], 0.3),
        ]);

        assert!(
            decoupling_proximity_readiness(&board, &[], &crate::scalar::scalar("1.0")).is_empty()
        );
        assert!(
            decoupling_proximity_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("1.0")
            )
            .is_empty()
        );
    }

    /// Retain the power warning among two thousand distant ground anchors.
    #[test]
    fn decoupling_proximity_readiness_culls_sparse_ground_fields() {
        let mut copper = vec![copper_disc("VDD_3V3", CopperKind::Pad, [0.0, 0.0], 0.3)];
        for index in 0..2_000 {
            copper.push(copper_disc(
                "GND",
                CopperKind::Pad,
                [100.0 + index as f64 * 2.0, 20.0],
                0.3,
            ));
        }
        let board = board_with_copper(copper);
        let start = Instant::now();

        let violations = decoupling_proximity_readiness(&board, &[], &crate::scalar::scalar("1.0"));

        assert_eq!(violations.len(), 1);
        assert!(
            start.elapsed().as_secs_f64() < 2.0,
            "decoupling proximity lookup should index sparse ground fields"
        );
    }

    /// Require an ESD warning for a USB data pad near the board edge with no protective
    /// neighbor.
    #[test]
    fn esd_protection_readiness_reports_unprotected_edge_connector_net() {
        let mut board = board_with_outline(square(0.0, 0.0, 20.0, 20.0));
        board.copper = vec![copper_rect(
            "USB_D_P",
            CopperKind::Pad,
            "F.Cu",
            0.4,
            8.0,
            1.0,
            8.6,
        )];

        let violations = esd_protection_readiness(
            &board,
            &[],
            &crate::scalar::scalar("1.0"),
            &crate::scalar::scalar("2.0"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "esd-protection-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("ESD"))
        );
    }

    /// Allow a nearby clamp or chassis anchor and an inset input beyond the edge review band.
    #[test]
    fn esd_protection_readiness_accepts_nearby_tvs_chassis_or_inset_net() {
        let mut board = board_with_outline(square(0.0, 0.0, 20.0, 20.0));
        board.copper = vec![
            copper_rect("USB_D_P", CopperKind::Pad, "F.Cu", 0.4, 8.0, 1.0, 8.6),
            copper_disc("USB_ESD_CLAMP", CopperKind::Pad, [1.5, 8.3], 0.12),
            copper_rect("USB_D_N", CopperKind::Pad, "F.Cu", 5.0, 8.0, 5.6, 8.6),
        ];

        assert!(
            esd_protection_readiness(
                &board,
                &[],
                &crate::scalar::scalar("1.0"),
                &crate::scalar::scalar("2.0")
            )
            .is_empty()
        );

        for net in ["TVS", "CHASSIS"] {
            board.copper[1].net = Some(net.to_string());
            let hits = esd_protection_readiness(
                &board,
                &[],
                &crate::scalar::scalar("1.0"),
                &crate::scalar::scalar("2.0"),
            );
            assert!(hits.is_empty(), "{net} {hits:?}");
        }
    }

    /// Require an EMI warning for the ADC trace inside the switching node keepout.
    #[test]
    fn switch_node_keepout_readiness_reports_nearby_non_ground_copper() {
        let board = board_with_copper(vec![
            copper_rect("BUCK_SW", CopperKind::Segment, "F.Cu", 0.0, 0.0, 1.0, 0.5),
            copper_rect("ADC_IN", CopperKind::Segment, "F.Cu", 1.2, 0.0, 2.0, 0.5),
            copper_rect("GND", CopperKind::Zone, "F.Cu", 0.0, 2.0, 2.0, 3.0),
        ]);

        let violations = switch_node_keepout_readiness(
            &board,
            &[],
            crate::scalar::scalar("0.3"),
            &crate::scalar::scalar("1e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "switch-node-keepout-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("EMI"))
        );
    }

    /// Exclude nearby ground and same-net copper while allowing a distant ADC trace.
    #[test]
    fn switch_node_keepout_readiness_allows_same_net_ground_and_distant_copper() {
        let board = board_with_copper(vec![
            copper_rect("BUCK_SW", CopperKind::Segment, "F.Cu", 0.0, 0.0, 1.0, 0.5),
            copper_rect("BUCK_SW", CopperKind::Pad, "F.Cu", 1.1, 0.0, 1.5, 0.5),
            copper_rect("GND", CopperKind::Zone, "F.Cu", 1.2, 0.0, 2.0, 0.5),
            copper_rect("ADC_IN", CopperKind::Segment, "F.Cu", 4.0, 0.0, 5.0, 0.5),
        ]);

        assert!(
            switch_node_keepout_readiness(
                &board,
                &[],
                crate::scalar::scalar("0.3"),
                &crate::scalar::scalar("1e-9"),
            )
            .is_empty()
        );
    }

    /// Report VBUS alone when IPC covers ground and the status LED needs no critical-net
    /// testpoint.
    #[test]
    fn testpoint_coverage_readiness_reports_critical_nets_missing_ipc_records() {
        let board = board_with_copper(vec![
            copper_disc("VBUS", CopperKind::Pad, [0.0, 0.0], 0.4),
            copper_disc("STATUS_LED", CopperKind::Pad, [5.0, 0.0], 0.4),
            copper_disc("GND", CopperKind::Pad, [10.0, 0.0], 0.4),
        ]);
        let ipc_points = vec![Ipc356Point {
            net: "GND".to_string(),
            reference: Some("TP1".to_string()),
            pin: Some("1".to_string()),
            location: [
                crate::geometry::exact_real(10.0),
                crate::geometry::exact_real(0.0),
            ],
            diameter: None,
            access_side: None,
            feature_type: None,
            soldermask: None,
        }];

        let violations = testpoint_coverage_readiness(&board, &ipc_points, &[]);

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "testpoint-coverage-readiness");
        assert_eq!(violations[0].layers, vec!["VBUS"]);
    }

    /// Match the lower-case IPC name to VBUS and leave the uncovered indicator net clear.
    #[test]
    fn testpoint_coverage_readiness_allows_covered_or_noncritical_nets() {
        let board = board_with_copper(vec![
            copper_disc("VBUS", CopperKind::Pad, [0.0, 0.0], 0.4),
            copper_disc("STATUS_LED", CopperKind::Pad, [5.0, 0.0], 0.4),
        ]);
        let ipc_points = vec![Ipc356Point {
            net: "vbus".to_string(),
            reference: Some("TP1".to_string()),
            pin: Some("1".to_string()),
            location: [
                crate::geometry::exact_real(0.0),
                crate::geometry::exact_real(0.0),
            ],
            diameter: None,
            access_side: None,
            feature_type: None,
            soldermask: None,
        }];

        assert!(testpoint_coverage_readiness(&board, &ipc_points, &[]).is_empty());
    }

    /// Identify the one missing supply among 2,000 covered critical nets within two seconds.
    #[test]
    fn testpoint_coverage_readiness_handles_sparse_critical_nets() {
        let mut copper = (0..2_000)
            .map(|index| {
                copper_disc(
                    &format!("VBUS_{index}"),
                    CopperKind::Pad,
                    [index as f64 * 2.0, 0.0],
                    0.4,
                )
            })
            .collect::<Vec<_>>();
        copper.push(copper_disc(
            "VDD_MISSING",
            CopperKind::Pad,
            [9_000.0, 0.0],
            0.4,
        ));
        let points = (0..2_000)
            .map(|index| Ipc356Point {
                net: format!("VBUS_{index}"),
                reference: Some(format!("TP{index}")),
                pin: Some("1".to_string()),
                location: [
                    crate::geometry::exact_real(index as f64 * 2.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: None,
                access_side: None,
                feature_type: None,
                soldermask: None,
            })
            .collect::<Vec<_>>();
        let board = board_with_copper(copper);

        let started = std::time::Instant::now();
        let violations = testpoint_coverage_readiness(&board, &points, &[]);

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].layers, vec!["VDD_MISSING"]);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "testpoint coverage should stay bounded on sparse critical-net sets"
        );
    }

    /// Preserve separate probe diameter, spacing and edge warnings alongside missing diameter,
    /// mask and side metadata.
    #[test]
    fn testpoint_accessibility_readiness_reports_probe_diameter_spacing_and_edge_risks() {
        let board = board_with_outline(square(0.0, 0.0, 20.0, 20.0));
        let ipc_points = vec![
            Ipc356Point {
                net: "GND".to_string(),
                reference: Some("TP1".to_string()),
                pin: Some("1".to_string()),
                location: [
                    crate::geometry::exact_real(0.8),
                    crate::geometry::exact_real(10.0),
                ],
                diameter: Some(crate::scalar::scalar("0.20")),
                access_side: None,
                feature_type: None,
                soldermask: None,
            },
            Ipc356Point {
                net: "VBUS".to_string(),
                reference: Some("TP2".to_string()),
                pin: Some("1".to_string()),
                location: [
                    crate::geometry::exact_real(1.1),
                    crate::geometry::exact_real(10.0),
                ],
                diameter: Some(crate::scalar::scalar("0.30")),
                access_side: None,
                feature_type: None,
                soldermask: None,
            },
            Ipc356Point {
                net: "RESET".to_string(),
                reference: Some("TP3".to_string()),
                pin: Some("1".to_string()),
                location: [
                    crate::geometry::exact_real(10.0),
                    crate::geometry::exact_real(10.0),
                ],
                diameter: None,
                access_side: None,
                feature_type: None,
                soldermask: None,
            },
        ];

        let violations = testpoint_accessibility_readiness(
            &board,
            &ipc_points,
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("0.20"),
            &crate::scalar::scalar("1.0"),
        );
        let messages = violations
            .iter()
            .filter_map(|violation| violation.message.as_deref())
            .collect::<Vec<_>>();

        assert!(
            messages
                .iter()
                .any(|message| message.contains("below minimum probe diameter"))
        );
        assert!(
            messages
                .iter()
                .any(|message| message.contains("below fixture edge clearance"))
        );
        assert!(
            messages
                .iter()
                .any(|message| message.contains("below fixture probe spacing"))
        );
        assert!(
            messages
                .iter()
                .any(|message| message.contains("no parsed probe diameter"))
        );
        assert!(
            messages
                .iter()
                .any(|message| message.contains("no soldermask access flag"))
        );
        assert!(
            messages
                .iter()
                .any(|message| message.contains("no parsed access side"))
        );
    }

    /// Accept two well separated, exposed top-side targets with sufficient diameter and edge
    /// clearance.
    #[test]
    fn testpoint_accessibility_readiness_allows_complete_accessible_points() {
        let board = board_with_outline(square(0.0, 0.0, 20.0, 20.0));
        let ipc_points = vec![
            Ipc356Point {
                net: "GND".to_string(),
                reference: Some("TP1".to_string()),
                pin: Some("1".to_string()),
                location: [
                    crate::geometry::exact_real(5.0),
                    crate::geometry::exact_real(5.0),
                ],
                diameter: Some(crate::scalar::scalar("0.35")),
                access_side: Some(Ipc356AccessSide::Top),
                feature_type: Some(Ipc356FeatureType::Smd),
                soldermask: Some(Ipc356Soldermask::Open),
            },
            Ipc356Point {
                net: "VBUS".to_string(),
                reference: Some("TP2".to_string()),
                pin: Some("1".to_string()),
                location: [
                    crate::geometry::exact_real(8.0),
                    crate::geometry::exact_real(5.0),
                ],
                diameter: Some(crate::scalar::scalar("0.35")),
                access_side: Some(Ipc356AccessSide::Top),
                feature_type: Some(Ipc356FeatureType::Smd),
                soldermask: Some(Ipc356Soldermask::Open),
            },
        ];

        assert!(
            testpoint_accessibility_readiness(
                &board,
                &ipc_points,
                &crate::scalar::scalar("0.25"),
                &crate::scalar::scalar("0.20"),
                &crate::scalar::scalar("1.0"),
            )
            .is_empty()
        );
    }

    /// Distinguish covered and unknown mask states from a surface mount target claiming access
    /// on both sides.
    #[test]
    fn testpoint_accessibility_readiness_reports_mask_and_side_metadata_risks() {
        let board = board_with_outline(square(0.0, 0.0, 20.0, 20.0));
        let ipc_points = vec![
            Ipc356Point {
                net: "TP_COVERED".to_string(),
                reference: Some("TP1".to_string()),
                pin: Some("1".to_string()),
                location: [
                    crate::geometry::exact_real(5.0),
                    crate::geometry::exact_real(5.0),
                ],
                diameter: Some(crate::scalar::scalar("0.35")),
                access_side: Some(Ipc356AccessSide::Top),
                feature_type: Some(Ipc356FeatureType::Smd),
                soldermask: Some(Ipc356Soldermask::Covered),
            },
            Ipc356Point {
                net: "TP_UNKNOWN".to_string(),
                reference: Some("TP2".to_string()),
                pin: Some("1".to_string()),
                location: [
                    crate::geometry::exact_real(8.0),
                    crate::geometry::exact_real(5.0),
                ],
                diameter: Some(crate::scalar::scalar("0.35")),
                access_side: Some(Ipc356AccessSide::Top),
                feature_type: Some(Ipc356FeatureType::Smd),
                soldermask: Some(Ipc356Soldermask::Unknown),
            },
            Ipc356Point {
                net: "TP_BOTH".to_string(),
                reference: Some("TP3".to_string()),
                pin: Some("1".to_string()),
                location: [
                    crate::geometry::exact_real(11.0),
                    crate::geometry::exact_real(5.0),
                ],
                diameter: Some(crate::scalar::scalar("0.35")),
                access_side: Some(Ipc356AccessSide::Both),
                feature_type: Some(Ipc356FeatureType::Smd),
                soldermask: Some(Ipc356Soldermask::Open),
            },
        ];

        let violations = testpoint_accessibility_readiness(
            &board,
            &ipc_points,
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("0.20"),
            &crate::scalar::scalar("1.0"),
        );
        let messages = violations
            .iter()
            .filter_map(|violation| violation.message.as_deref())
            .collect::<Vec<_>>();

        assert!(
            messages
                .iter()
                .any(|message| message.contains("marked soldermask-covered"))
        );
        assert!(
            messages
                .iter()
                .any(|message| message.contains("unknown soldermask access"))
        );
        assert!(
            messages
                .iter()
                .any(|message| message.contains("accessible from both sides"))
        );
    }

    /// Name both sides when a top-access IPC record coincides with a bottom-only pad on the
    /// same net.
    #[test]
    fn testpoint_accessibility_readiness_reports_ipc_side_disagreeing_with_kicad_pad_side() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: vec![copper_disc_on_layer(
                "USB_D+",
                CopperKind::Pad,
                "B.Cu",
                [5.0, 5.0],
                0.20,
            )],
            drills: Vec::new(),
            board_outline: Some(region(vec![square(0.0, 0.0, 20.0, 20.0)])),
            panel_features: None,
        };
        let ipc_points = vec![Ipc356Point {
            net: "USB_D+".to_string(),
            reference: Some("TP1".to_string()),
            pin: Some("1".to_string()),
            location: [
                crate::geometry::exact_real(5.0),
                crate::geometry::exact_real(5.0),
            ],
            diameter: Some(crate::scalar::scalar("0.35")),
            access_side: Some(Ipc356AccessSide::Top),
            feature_type: Some(Ipc356FeatureType::Smd),
            soldermask: Some(Ipc356Soldermask::Open),
        }];

        let violations = testpoint_accessibility_readiness(
            &board,
            &ipc_points,
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("0.20"),
            &crate::scalar::scalar("1.0"),
        );

        assert!(violations.iter().any(|violation| {
            violation.message.as_deref().is_some_and(|message| {
                message.contains("access side is top")
                    && message.contains("KiCad pad/via copper is only on bottom")
            })
        }));
    }

    /// Suppress the side disagreement message when the bottom-access record matches the bottom
    /// pad.
    #[test]
    fn testpoint_accessibility_readiness_allows_ipc_side_matching_kicad_pad_side() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: vec![copper_disc_on_layer(
                "USB_D+",
                CopperKind::Pad,
                "B.Cu",
                [5.0, 5.0],
                0.20,
            )],
            drills: Vec::new(),
            board_outline: Some(region(vec![square(0.0, 0.0, 20.0, 20.0)])),
            panel_features: None,
        };
        let ipc_points = vec![Ipc356Point {
            net: "USB_D+".to_string(),
            reference: Some("TP1".to_string()),
            pin: Some("1".to_string()),
            location: [
                crate::geometry::exact_real(5.0),
                crate::geometry::exact_real(5.0),
            ],
            diameter: Some(crate::scalar::scalar("0.35")),
            access_side: Some(Ipc356AccessSide::Bottom),
            feature_type: Some(Ipc356FeatureType::Smd),
            soldermask: Some(Ipc356Soldermask::Open),
        }];
        let messages = testpoint_accessibility_readiness(
            &board,
            &ipc_points,
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("0.20"),
            &crate::scalar::scalar("1.0"),
        )
        .into_iter()
        .filter_map(|violation| violation.message)
        .collect::<Vec<_>>();

        assert!(
            !messages
                .iter()
                .any(|message| message.contains("nearby same-net KiCad pad/via copper"))
        );
    }

    /// A lone nonplated hole near the edge must trigger both count and edge clearance
    /// messages.
    #[test]
    fn tooling_hole_readiness_reports_missing_or_edge_close_tooling_holes() {
        let mut board = board_with_outline(square(0.0, 0.0, 20.0, 20.0));
        board.drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.8),
                crate::geometry::exact_real(10.0),
            ],
            diameter: crate::scalar::scalar("1.0"),
            net: None,
            plated: false,
        }];

        let violations = tooling_hole_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.8"),
            &crate::scalar::scalar("4.0"),
            &crate::scalar::scalar("1.0"),
        );
        let messages = violations
            .iter()
            .filter_map(|violation| violation.message.as_deref())
            .collect::<Vec<_>>();

        assert!(
            messages
                .iter()
                .any(|message| message.contains("found 1 likely tooling hole"))
        );
        assert!(
            messages
                .iter()
                .any(|message| message.contains("below fixture edge clearance"))
        );
    }

    /// Count an inset board hole and an inset sidecar hole together as two tooling candidates.
    #[test]
    fn tooling_hole_readiness_accepts_inset_board_and_sidecar_tooling_holes() {
        let mut board = board_with_outline(square(0.0, 0.0, 20.0, 20.0));
        board.drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(5.0),
                crate::geometry::exact_real(5.0),
            ],
            diameter: crate::scalar::scalar("1.5"),
            net: None,
            plated: false,
        }];
        let sidecar_drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(15.0),
                crate::geometry::exact_real(15.0),
            ],
            diameter: crate::scalar::scalar("1.5"),
            net: None,
            plated: false,
        }];

        assert!(
            tooling_hole_readiness(
                &board,
                &sidecar_drills,
                &crate::scalar::scalar("0.8"),
                &crate::scalar::scalar("4.0"),
                &crate::scalar::scalar("1.0"),
            )
            .is_empty()
        );
    }

    /// Separate two inset candidates from 2,000 undersized drills within the two-second
    /// fixture limit.
    #[test]
    fn tooling_hole_readiness_filters_sparse_drill_tables() {
        let mut board = board_with_outline(square(0.0, 0.0, 100.0, 100.0));
        board.drills = (0..2_000)
            .map(|index| DrillFeature {
                location: [
                    crate::geometry::exact_real(200.0 + index as f64 * 2.0),
                    crate::geometry::exact_real(200.0),
                ],
                diameter: crate::scalar::scalar("0.40"),
                net: None,
                plated: false,
            })
            .chain([
                DrillFeature {
                    location: [
                        crate::geometry::exact_real(10.0),
                        crate::geometry::exact_real(10.0),
                    ],
                    diameter: crate::scalar::scalar("1.50"),
                    net: None,
                    plated: false,
                },
                DrillFeature {
                    location: [
                        crate::geometry::exact_real(90.0),
                        crate::geometry::exact_real(90.0),
                    ],
                    diameter: crate::scalar::scalar("1.50"),
                    net: None,
                    plated: false,
                },
            ])
            .collect();

        let started = std::time::Instant::now();
        let violations = tooling_hole_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.8"),
            &crate::scalar::scalar("4.0"),
            &crate::scalar::scalar("1.0"),
        );

        assert!(violations.is_empty());
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "tooling-hole readiness should filter sparse drill tables before outline edge review"
        );
    }

    /// Retain both the small diameter and out-of-range center spacing messages for an uneven
    /// row of nonplated holes.
    #[test]
    fn mouse_bite_readiness_reports_bad_diameter_and_spacing() {
        let sidecar_drills = vec![
            DrillFeature {
                location: [
                    crate::geometry::exact_real(0.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.20"),
                net: None,
                plated: false,
            },
            DrillFeature {
                location: [
                    crate::geometry::exact_real(0.30),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.30"),
                net: None,
                plated: false,
            },
            DrillFeature {
                location: [
                    crate::geometry::exact_real(2.00),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.30"),
                net: None,
                plated: false,
            },
        ];

        let violations = mouse_bite_readiness(
            &board_with_copper(Vec::new()),
            &sidecar_drills,
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("0.50"),
            &crate::scalar::scalar("0.40"),
            &crate::scalar::scalar("1.20"),
        );
        let messages = violations
            .iter()
            .filter_map(|violation| violation.message.as_deref())
            .collect::<Vec<_>>();

        assert!(
            messages
                .iter()
                .any(|message| message.contains("diameter") && message.contains("below minimum"))
        );
        assert!(
            messages
                .iter()
                .any(|message| message.contains("center spacing")
                    && message.contains("outside expected range"))
        );
    }

    /// Accept three nonplated sidecar holes of diameter 0.30 at a nominal 0.70 pitch.
    #[test]
    fn mouse_bite_readiness_accepts_reasonable_small_npth_rows() {
        let sidecar_drills = vec![
            DrillFeature {
                location: [
                    crate::geometry::exact_real(0.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.30"),
                net: None,
                plated: false,
            },
            DrillFeature {
                location: [
                    crate::geometry::exact_real(0.70),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.30"),
                net: None,
                plated: false,
            },
            DrillFeature {
                location: [
                    crate::geometry::exact_real(1.40),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.30"),
                net: None,
                plated: false,
            },
        ];

        assert!(
            mouse_bite_readiness(
                &board_with_copper(Vec::new()),
                &sidecar_drills,
                &crate::scalar::scalar("0.25"),
                &crate::scalar::scalar("0.50"),
                &crate::scalar::scalar("0.40"),
                &crate::scalar::scalar("1.20")
            )
            .is_empty()
        );
    }

    /// Flag the front fiducial near the edge and the lack of fiducials on populated back
    /// copper.
    #[test]
    fn fiducial_readiness_reports_missing_and_edge_close_fiducials() {
        let mut board = board_with_outline(square(0.0, 0.0, 20.0, 20.0));
        board.copper = vec![
            unnetted_copper_disc_on_layer("F.Cu", [5.0, 5.0], 0.5),
            unnetted_copper_disc_on_layer("F.Cu", [0.6, 10.0], 0.5),
            copper_disc_on_layer("GND", CopperKind::Pad, "B.Cu", [10.0, 10.0], 0.5),
        ];

        let violations = fiducial_readiness(&board, &[], &crate::scalar::scalar("1.0"));

        assert!(violations.iter().any(|violation| {
            violation
                .message
                .as_deref()
                .is_some_and(|message| message.contains("likely fiducial is"))
        }));
        assert!(violations.iter().any(|violation| {
            violation.layers == vec!["B.Cu"]
                && violation
                    .message
                    .as_deref()
                    .is_some_and(|message| message.contains("0 likely fiducial"))
        }));
    }

    /// Accept two widely separated unassigned pads inset on the same populated face.
    #[test]
    fn fiducial_readiness_allows_two_inset_side_fiducials() {
        let mut board = board_with_outline(square(0.0, 0.0, 20.0, 20.0));
        board.copper = vec![
            unnetted_copper_disc_on_layer("F.Cu", [4.0, 4.0], 0.5),
            unnetted_copper_disc_on_layer("F.Cu", [16.0, 16.0], 0.5),
        ];

        assert!(fiducial_readiness(&board, &[], &crate::scalar::scalar("1.0")).is_empty());
    }

    /// Clear 2,000 interior fiducial candidates on a rectangular board within two seconds.
    #[test]
    fn fiducial_readiness_culls_sparse_rectangular_interior_targets() {
        let mut board = board_with_outline(square(0.0, 0.0, 200.0, 200.0));
        board.copper = (0..2_000)
            .map(|index| {
                unnetted_copper_disc_on_layer(
                    "F.Cu",
                    [
                        20.0 + (index % 80) as f64 * 2.0,
                        20.0 + (index / 80) as f64 * 2.0,
                    ],
                    0.30,
                )
            })
            .collect();

        let started = std::time::Instant::now();
        let violations = fiducial_readiness(&board, &[], &crate::scalar::scalar("1.0"));

        assert!(violations.is_empty());
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "fiducial readiness should reject interior rectangular-board fiducials before exact outline distance"
        );
    }

    /// Report zero local fiducials for the dense pad array even with two remote targets on its
    /// layer.
    #[test]
    fn local_fiducial_readiness_reports_dense_clusters_without_nearby_fiducials() {
        let mut copper = dense_pad_cluster();
        copper.push(unnetted_copper_disc_on_layer("F.Cu", [20.0, 20.0], 0.5));
        copper.push(unnetted_copper_disc_on_layer("F.Cu", [22.0, 20.0], 0.5));

        let violations = local_fiducial_readiness(
            &board_with_copper(copper),
            &[],
            &crate::geometry::exact_real(0.8),
            &crate::geometry::exact_real(5.0),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "local-fiducial-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("only 0 likely local fiducial"))
        );
    }

    /// Allow a dense array with two neighboring targets and a sparse row without any targets.
    #[test]
    fn local_fiducial_readiness_accepts_nearby_local_fiducials_or_sparse_pads() {
        let mut copper = dense_pad_cluster();
        copper.push(unnetted_copper_disc_on_layer("F.Cu", [0.0, 3.0], 0.5));
        copper.push(unnetted_copper_disc_on_layer("F.Cu", [3.0, 0.0], 0.5));

        assert!(
            local_fiducial_readiness(
                &board_with_copper(copper),
                &[],
                &crate::geometry::exact_real(0.8),
                &crate::geometry::exact_real(5.0),
            )
            .is_empty()
        );

        let sparse = (0..8)
            .map(|index| {
                copper_disc(
                    &format!("PAD_{index}"),
                    CopperKind::Pad,
                    [index as f64, 0.0],
                    0.12,
                )
            })
            .collect::<Vec<_>>();
        assert!(
            local_fiducial_readiness(
                &board_with_copper(sparse),
                &[],
                &crate::geometry::exact_real(0.8),
                &crate::geometry::exact_real(5.0),
            )
            .is_empty()
        );
    }

    /// Flag the four-by-four array of half-pitch pads when no escape via is present.
    #[test]
    fn dense_pad_escape_readiness_reports_fine_pitch_cluster_without_escape_vias() {
        let board = board_with_copper(dense_pad_cluster());

        let violations = dense_pad_escape_readiness(
            &board,
            &[],
            &crate::geometry::exact_real(0.8),
            &crate::geometry::exact_real(2.0),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "dense-pad-escape-readiness");
    }

    /// Accept a row at unit pitch and a dense array with a via at its center.
    #[test]
    fn dense_pad_escape_readiness_allows_sparse_or_via_escaped_clusters() {
        let mut sparse = Vec::new();
        for index in 0..16 {
            sparse.push(copper_disc(
                &format!("PAD_{index}"),
                CopperKind::Pad,
                [index as f64, 0.0],
                0.12,
            ));
        }
        assert!(
            dense_pad_escape_readiness(
                &board_with_copper(sparse),
                &[],
                &crate::geometry::exact_real(0.8),
                &crate::geometry::exact_real(2.0),
            )
            .is_empty()
        );

        let mut escaped = dense_pad_cluster();
        escaped.push(copper_disc("ESCAPE", CopperKind::Via, [0.75, 0.75], 0.15));

        assert!(
            dense_pad_escape_readiness(
                &board_with_copper(escaped),
                &[],
                &crate::geometry::exact_real(0.8),
                &crate::geometry::exact_real(2.0),
            )
            .is_empty()
        );
    }

    /// Require one thermal via array warning across equal-sized ground and GPIO pads without
    /// vias.
    #[test]
    fn thermal_pad_via_readiness_reports_large_power_or_ground_pads_without_vias() {
        let board = board_with_copper(vec![
            copper_rect("GND", CopperKind::Pad, "F.Cu", 0.0, 0.0, 3.0, 3.0),
            copper_rect("GPIO", CopperKind::Pad, "F.Cu", 5.0, 0.0, 8.0, 3.0),
        ]);

        let violations = thermal_pad_via_readiness(&board, &[], &crate::scalar::scalar("2.0"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "thermal-pad-via-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("thermal via array"))
        );
    }

    /// Accept a central ground via inside a large ground pad.
    #[test]
    fn thermal_pad_via_readiness_accepts_same_net_via_in_large_pad() {
        let board = board_with_copper(vec![
            copper_rect("GND", CopperKind::Pad, "F.Cu", 0.0, 0.0, 3.0, 3.0),
            copper_disc("GND", CopperKind::Via, [1.5, 1.5], 0.12),
        ]);

        assert!(thermal_pad_via_readiness(&board, &[], &crate::scalar::scalar("2.0")).is_empty());
    }

    /// A distant matching zone leaves a regulator output pad without local heat spreading.
    #[test]
    fn thermal_copper_area_readiness_reports_power_feature_without_nearby_zone() {
        let board = board_with_copper(vec![
            copper_disc("VREG_OUT", CopperKind::Pad, [0.0, 0.0], 0.30),
            copper_rect("VREG_OUT", CopperKind::Zone, "F.Cu", 5.0, 0.0, 7.0, 2.0),
        ]);

        let violations = thermal_copper_area_readiness(&board, &[], &crate::scalar::scalar("2.0"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "thermal-copper-area-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("heat spreading"))
        );
    }

    /// Accept a matching zone near the regulator pad and leave an isolated GPIO pad clear.
    #[test]
    fn thermal_copper_area_readiness_accepts_nearby_same_net_zone_or_low_power_net() {
        let board = board_with_copper(vec![
            copper_disc("VREG_OUT", CopperKind::Pad, [0.0, 0.0], 0.30),
            copper_rect("VREG_OUT", CopperKind::Zone, "F.Cu", 0.8, 0.0, 2.0, 1.0),
            copper_disc("GPIO1", CopperKind::Pad, [5.0, 0.0], 0.30),
        ]);

        assert!(
            thermal_copper_area_readiness(&board, &[], &crate::scalar::scalar("2.0")).is_empty()
        );
    }

    /// Require a derating warning where LED power and sensor pads fall within the spacing
    /// limit.
    #[test]
    fn hot_component_spacing_readiness_reports_hot_feature_near_neighbor() {
        let board = board_with_copper(vec![
            copper_rect("LED_PWR", CopperKind::Pad, "F.Cu", 0.0, 0.0, 1.0, 1.0),
            copper_rect("SENSOR_OUT", CopperKind::Pad, "F.Cu", 1.2, 0.0, 2.0, 1.0),
            copper_rect("GND", CopperKind::Zone, "F.Cu", 0.0, 2.0, 2.0, 3.0),
        ]);

        let violations = hot_component_spacing_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.3"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "hot-component-spacing-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("derating"))
        );
    }

    /// Allow a nearby same-net zone with more distant ground copper and a remote sensor pad.
    #[test]
    fn hot_component_spacing_readiness_allows_ground_same_net_or_distant_neighbors() {
        let board = board_with_copper(vec![
            copper_rect("LED_PWR", CopperKind::Pad, "F.Cu", 0.0, 0.0, 1.0, 1.0),
            copper_rect("LED_PWR", CopperKind::Zone, "F.Cu", 1.2, 0.0, 2.0, 1.0),
            copper_rect("GND", CopperKind::Zone, "F.Cu", 1.2, 1.5, 2.0, 2.5),
            copper_rect("SENSOR_OUT", CopperKind::Pad, "F.Cu", 5.0, 0.0, 6.0, 1.0),
        ]);

        assert!(
            hot_component_spacing_readiness(
                &board,
                &[],
                &crate::scalar::scalar("0.3"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
    }

    /// A nonplated hole beside the heater pad must trigger a heatsink clearance warning.
    #[test]
    fn thermal_mechanical_keepout_readiness_reports_hot_feature_near_hole() {
        let mut board = board_with_copper(vec![copper_rect(
            "HEATER_OUT",
            CopperKind::Pad,
            "F.Cu",
            0.0,
            0.0,
            1.0,
            1.0,
        )]);
        board.drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(1.4),
                crate::geometry::exact_real(0.5),
            ],
            diameter: crate::scalar::scalar("0.8"),
            net: None,
            plated: false,
        }];

        let violations = thermal_mechanical_keepout_readiness(
            &board,
            &[],
            &[],
            &crate::scalar::scalar("0.2"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "thermal-mechanical-keepout-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("heatsink"))
        );
    }

    /// Allow a nearby plated heater drill and a distant nonplated sidecar hole.
    #[test]
    fn thermal_mechanical_keepout_readiness_accepts_distant_or_plated_holes() {
        let mut board = board_with_copper(vec![copper_rect(
            "HEATER_OUT",
            CopperKind::Pad,
            "F.Cu",
            0.0,
            0.0,
            1.0,
            1.0,
        )]);
        board.drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(1.4),
                crate::geometry::exact_real(0.5),
            ],
            diameter: crate::scalar::scalar("0.8"),
            net: Some("HEATER_OUT".to_string()),
            plated: true,
        }];
        let sidecar_drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(5.0),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.8"),
            net: None,
            plated: false,
        }];

        assert!(
            thermal_mechanical_keepout_readiness(
                &board,
                &sidecar_drills,
                &[],
                &crate::scalar::scalar("0.2"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
    }

    /// Require a nearby ground stitch for an isolated USB via.
    #[test]
    fn return_path_readiness_reports_high_speed_via_without_ground_stitch() {
        let board = board_with_copper(vec![copper_disc(
            "USB_D+",
            CopperKind::Via,
            [0.0, 0.0],
            0.12,
        )]);

        let violations = return_path_readiness(&board, &crate::scalar::scalar("0.50"), &[]);

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "return-path-readiness");
    }

    /// Accept a grounded transition and skip ordinary signal vias.
    #[test]
    fn return_path_readiness_allows_nearby_ground_stitch_or_low_speed_vias() {
        let board = board_with_copper(vec![
            copper_disc("USB_D+", CopperKind::Via, [0.0, 0.0], 0.12),
            copper_disc("GND", CopperKind::Via, [0.30, 0.0], 0.12),
            copper_disc("GPIO1", CopperKind::Via, [2.0, 0.0], 0.12),
        ]);

        assert!(return_path_readiness(&board, &crate::scalar::scalar("0.50"), &[]).is_empty());
    }

    /// Restrict the PCIe via warning to its selected layer.
    #[test]
    fn return_path_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![copper_disc_on_layer(
            "PCIE_RX0",
            CopperKind::Via,
            "B.Cu",
            [0.0, 0.0],
            0.12,
        )]);

        assert!(
            return_path_readiness(
                &board,
                &crate::scalar::scalar("0.50"),
                &["F.Cu".to_string()]
            )
            .is_empty()
        );
        assert_eq!(
            return_path_readiness(
                &board,
                &crate::scalar::scalar("0.50"),
                &["B.Cu".to_string()]
            )
            .len(),
            1
        );
    }

    /// Retain the missing return among two thousand distant ground vias.
    #[test]
    fn return_path_readiness_culls_sparse_ground_vias() {
        let board = board_with_copper(
            (0..2_000)
                .map(|index| {
                    copper_disc(
                        "GND",
                        CopperKind::Via,
                        [100.0 + index as f64 * 2.0, 50.0],
                        0.10,
                    )
                })
                .chain([copper_disc("USB_D+", CopperKind::Via, [0.0, 0.0], 0.12)])
                .collect(),
        );

        let start = Instant::now();
        let violations = return_path_readiness(&board, &crate::scalar::scalar("0.50"), &[]);

        assert_eq!(violations.len(), 1);
        assert!(
            start.elapsed().as_secs_f64() < 2.0,
            "return-path via stitching should index sparse ground-via fields"
        );
    }

    /// Exercise trace gaps to another trace, an end pad and a nearby via.
    #[test]
    fn net_spacing_distance_fallback_covers_trace_clearances() {
        assert_eq!(
            net_spacing(
                &board_with_copper(vec![
                    copper_line("A", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.1),
                    copper_line("B", CopperKind::Segment, [0.0, 0.18], [1.0, 0.18], 0.1),
                ]),
                &crate::scalar::scalar("0.10"),
                &[],
                &crate::scalar::scalar("1.0e-9"),
            )
            .len(),
            1
        );

        assert_eq!(
            net_spacing(
                &board_with_copper(vec![
                    copper_line("A", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.1),
                    copper_disc("B", CopperKind::Pad, [1.15, 0.0], 0.06),
                ]),
                &crate::scalar::scalar("0.10"),
                &[],
                &crate::scalar::scalar("1.0e-9"),
            )
            .len(),
            1
        );

        assert_eq!(
            net_spacing(
                &board_with_copper(vec![
                    copper_line("A", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.1),
                    copper_disc("B", CopperKind::Via, [0.5, 0.20], 0.06),
                ]),
                &crate::scalar::scalar("0.10"),
                &[],
                &crate::scalar::scalar("1.0e-9"),
            )
            .len(),
            1
        );
    }

    /// Clear parallel traces separated by twice the 0.10 mm limit.
    #[test]
    fn net_spacing_allows_trace_clearances_above_threshold() {
        let board = board_with_copper(vec![
            copper_line("A", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.1),
            copper_line("B", CopperKind::Segment, [0.0, 0.30], [1.0, 0.30], 0.1),
        ]);

        assert!(
            net_spacing(
                &board,
                &crate::scalar::scalar("0.10"),
                &[],
                &crate::scalar::scalar("1.0e-9"),
            )
            .is_empty()
        );
    }

    /// Isolate one overlap among two thousand remote nets within the time limit.
    #[test]
    fn net_spacing_culls_sparse_different_net_fields() {
        let mut copper = (0..2_000)
            .map(|index| {
                copper_disc(
                    &format!("SIG{index}"),
                    CopperKind::Pad,
                    [100.0 + index as f64 * 2.0, 100.0],
                    0.10,
                )
            })
            .collect::<Vec<_>>();
        copper.push(copper_disc("A", CopperKind::Pad, [0.0, 0.0], 0.20));
        copper.push(copper_disc("B", CopperKind::Pad, [0.25, 0.0], 0.20));

        let started = Instant::now();
        let violations = net_spacing(
            &board_with_copper(copper),
            &crate::scalar::scalar("0.10"),
            &[],
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "different-net-spacing");
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "different-net spacing should use native envelopes before exact pair checks"
        );
    }

    /// Of two circular drill proxies along the same trace, only the closer one violates
    /// clearance. No routed slot path enters this check.
    #[test]
    fn drill_to_copper_clearance_flags_hole_trace_and_slot_trace_cases() {
        let trace = copper_line("SIG", CopperKind::Segment, [0.0, 0.0], [2.0, 0.0], 0.1);
        let board = BoardModel {
            source: "test".to_string(),
            copper: vec![trace],
            drills: Vec::new(),
            board_outline: None,
            panel_features: None,
        };
        let extra_drills = vec![
            DrillFeature {
                location: [
                    crate::geometry::exact_real(0.5),
                    crate::geometry::exact_real(0.18),
                ],
                diameter: crate::scalar::scalar("0.2"),
                net: None,
                plated: false,
            },
            DrillFeature {
                location: [
                    crate::geometry::exact_real(1.5),
                    crate::geometry::exact_real(0.32),
                ],
                diameter: crate::scalar::scalar("0.2"),
                net: None,
                plated: false,
            },
        ];

        let violations = drill_to_copper_clearance(
            &board,
            &extra_drills,
            &crate::scalar::scalar("0.15"),
            &[],
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "drill-to-copper-clearance");
        assert_eq!(violations[0].locations, [[0.5, 0.18]]);
    }

    /// Require the drill crossing a back trace to be reported only when that layer is
    /// selected.
    #[test]
    fn drill_to_copper_clearance_respects_layer_selection() {
        let trace = copper_line_on_layer(
            "SIG",
            CopperKind::Segment,
            "B.Cu",
            [0.0, 0.0],
            [2.0, 0.0],
            0.10,
        );
        let board = BoardModel {
            source: "test".to_string(),
            copper: vec![trace],
            drills: Vec::new(),
            board_outline: None,
            panel_features: None,
        };
        let extra_drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(1.0),
                crate::geometry::exact_real(0.06),
            ],
            diameter: crate::scalar::scalar("0.1"),
            net: None,
            plated: false,
        }];

        let unselected = drill_to_copper_clearance(
            &board,
            &extra_drills,
            &crate::scalar::scalar("0.02"),
            &["F.Cu".to_string()],
            &crate::scalar::scalar("1.0e-9"),
        );
        let selected = drill_to_copper_clearance(
            &board,
            &extra_drills,
            &crate::scalar::scalar("0.02"),
            &["B.Cu".to_string()],
            &crate::scalar::scalar("1.0e-9"),
        );

        assert!(unselected.is_empty());
        assert_eq!(selected.len(), 1);
    }

    /// Move a sidecar hole into the trace keepout. Preserve the board hit and add the second
    /// location in source order.
    #[test]
    fn drill_to_copper_clearance_includes_sidecar_drills() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: vec![copper_line(
                "SIG",
                CopperKind::Segment,
                [0.0, 0.0],
                [2.0, 0.0],
                0.10,
            )],
            drills: vec![DrillFeature {
                location: [
                    crate::geometry::exact_real(0.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.8"),
                net: None,
                plated: false,
            }],
            board_outline: None,
            panel_features: None,
        };
        let sidecar_drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(1.2),
                crate::geometry::exact_real(0.55),
            ],
            diameter: crate::scalar::scalar("0.4"),
            net: None,
            plated: false,
        }];

        let violations = drill_to_copper_clearance(
            &board,
            &sidecar_drills,
            &crate::scalar::scalar("0.15"),
            &[],
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].locations, [[0.0, 0.0]]);

        let mut close = sidecar_drills;
        close[0].location[1] = crate::scalar::scalar("0.25");
        let both = drill_to_copper_clearance(
            &board,
            &close,
            &crate::scalar::scalar("0.15"),
            &[],
            &crate::scalar::scalar("1.0e-9"),
        );
        assert_eq!(both.len(), 2, "{both:?}");
        assert!(
            both.iter()
                .all(|hit| hit.check == "drill-to-copper-clearance")
        );
        assert_eq!(both[0].locations, [[0.0, 0.0]]);
        assert_eq!(both[1].locations, [[1.2, 0.25]]);
    }

    /// Exempt a plated drill passing through copper assigned to the same ground net.
    #[test]
    fn drill_to_copper_clearance_ignores_same_net_plated_drills() {
        let trace = copper_line("GND", CopperKind::Segment, [0.0, 0.0], [2.0, 0.0], 0.1);
        let board = BoardModel {
            source: "test".to_string(),
            copper: vec![trace],
            drills: vec![DrillFeature {
                location: [
                    crate::geometry::exact_real(1.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.3"),
                net: Some("GND".to_string()),
                plated: true,
            }],
            board_outline: None,
            panel_features: None,
        };

        let violations = drill_to_copper_clearance(
            &board,
            &[],
            &crate::scalar::scalar("0.15"),
            &[],
            &crate::scalar::scalar("1.0e-9"),
        );

        assert!(violations.is_empty());
    }

    /// A matching ground net cannot exempt a nonplated hole from the trace clearance check.
    #[test]
    fn drill_to_copper_clearance_flags_same_net_npth_drills() {
        let trace = copper_line("GND", CopperKind::Segment, [0.0, 0.0], [2.0, 0.0], 0.1);
        let board = BoardModel {
            source: "test".to_string(),
            copper: vec![trace],
            drills: vec![DrillFeature {
                location: [
                    crate::geometry::exact_real(1.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.3"),
                net: Some("GND".to_string()),
                plated: false,
            }],
            board_outline: None,
            panel_features: None,
        };

        let violations = drill_to_copper_clearance(
            &board,
            &[],
            &crate::scalar::scalar("0.15"),
            &[],
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "drill-to-copper-clearance");
    }

    /// Separate the slightly larger binary64 spacing from exact tangency and an overlap too
    /// small to distinguish in the report.
    #[test]
    fn drill_spacing_allows_tangent_drills_at_zero_clearance() {
        let drills = vec![
            DrillFeature {
                location: [
                    crate::geometry::exact_real(0.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.4"),
                net: None,
                plated: false,
            },
            DrillFeature {
                location: [
                    crate::geometry::exact_real(0.4),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.4"),
                net: None,
                plated: false,
            },
        ];

        assert!(drill_spacing(&drills, &[], &crate::scalar::scalar("0.0")).is_empty());

        let tangent = crate::scalar::scalar("0.4");
        assert!(
            crate::scalar::try_compare(&drills[1].location[0], &tangent)
                .unwrap()
                .is_gt()
        );
        let mut pair = drills;
        pair[1].location[0] = tangent.clone();
        assert!(drill_spacing(&pair, &[], &crate::Scalar::zero()).is_empty());

        pair[1].location[0] = tangent - crate::scalar::scalar("1e-20");
        let overlap = drill_spacing(&pair, &[], &crate::Scalar::zero());
        assert_eq!(overlap.len(), 1, "{overlap:?}");
        assert_eq!(overlap[0].check, "drill-spacing");
        assert_eq!(overlap[0].locations, [[0.0, 0.0], [0.4, 0.0]]);
    }

    /// Require all three unordered pairs when the two outer holes and the intervening drill
    /// are too close.
    #[test]
    fn drill_spacing_reports_multiple_violating_pairs() {
        let drills = vec![
            DrillFeature {
                location: [
                    crate::geometry::exact_real(0.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.4"),
                net: None,
                plated: false,
            },
            DrillFeature {
                location: [
                    crate::geometry::exact_real(0.2),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.4"),
                net: None,
                plated: false,
            },
            DrillFeature {
                location: [
                    crate::geometry::exact_real(0.4),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.4"),
                net: None,
                plated: false,
            },
        ];

        assert_eq!(
            drill_spacing(&drills, &[], &crate::scalar::scalar("0.20")).len(),
            3
        );
    }

    /// Check an exact 0.02 mm diameter difference at and just above the allowed tolerance.
    #[test]
    fn drill_table_consistency_treats_exact_matches_with_tolerance_as_clean() {
        let board_drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.0),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.30"),
            net: None,
            plated: true,
        }];
        let excellon_drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.001),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.32"),
            net: None,
            plated: true,
        }];

        assert!(
            drill_table_consistency(
                &board_drills,
                &excellon_drills,
                &[],
                &crate::scalar::scalar("0.04")
            )
            .is_empty()
        );
        let compare = |limit| {
            drill_table_consistency(
                &board_drills,
                &excellon_drills,
                &[],
                &crate::scalar::scalar(limit),
            )
        };
        assert!(compare("0.02").is_empty());
        let rows = compare("0.019999999999999999999");
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].check, "drill-table-consistency");
        assert_eq!(rows[0].layers, ["KiCad drills", "Excellon drills"]);
    }

    /// Require both conflicts when Excellon differs from the board and the IPC record.
    #[test]
    fn drill_table_consistency_reports_kicad_excellon_and_ipc_conflicts() {
        let board_drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.0),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.20"),
            net: None,
            plated: true,
        }];
        let excellon_drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.001),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.35"),
            net: None,
            plated: true,
        }];
        let points = vec![Ipc356Point {
            net: "SIG".to_string(),
            reference: Some("X1".to_string()),
            pin: Some("1".to_string()),
            location: [
                crate::geometry::exact_real(0.001),
                crate::geometry::exact_real(0.0),
            ],
            diameter: Some(crate::scalar::scalar("0.50")),
            access_side: None,
            feature_type: None,
            soldermask: None,
        }];

        let violations = drill_table_consistency(
            &board_drills,
            &excellon_drills,
            &points,
            &crate::scalar::scalar("0.04"),
        );

        assert_eq!(violations.len(), 2);
    }

    /// Report only the pair at nominal pitch 0.55 when the required edge gap is 0.20.
    #[test]
    fn drill_spacing_flags_close_holes_and_allows_compliant_holes() {
        let drills = vec![
            DrillFeature {
                location: [
                    crate::geometry::exact_real(0.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.4"),
                net: None,
                plated: false,
            },
            DrillFeature {
                location: [
                    crate::geometry::exact_real(0.55),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.4"),
                net: None,
                plated: false,
            },
            DrillFeature {
                location: [
                    crate::geometry::exact_real(2.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.4"),
                net: None,
                plated: false,
            },
        ];

        let violations = drill_spacing(&drills, &[], &crate::scalar::scalar("0.20"));

        assert_eq!(violations.len(), 1);
        assert!(
            violations[0]
                .message
                .as_deref()
                .unwrap()
                .contains("below clearance")
        );
    }

    /// Retain both markers when a plated board drill and an Excellon hit violate spacing.
    #[test]
    fn drill_spacing_includes_excellon_sidecar_hits() {
        let board_drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.0),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.4"),
            net: Some("GND".to_string()),
            plated: true,
        }];
        let excellon_drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.5),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.3"),
            net: None,
            plated: false,
        }];

        let violations = drill_spacing(
            &board_drills,
            &excellon_drills,
            &crate::scalar::scalar("0.20"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].locations.len(), 2);
    }

    /// Fail the left-edge clearance when the bore leaves about 0.20 against a minimum of 0.25.
    #[test]
    fn board_outline_drill_clearance_reports_hole_near_edge() {
        let outline = region(vec![square(0.0, 0.0, 10.0, 10.0)]);
        let drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.4),
                crate::geometry::exact_real(5.0),
            ],
            diameter: crate::scalar::scalar("0.4"),
            net: None,
            plated: false,
        }];

        let violations = board_outline_drill_clearance(
            "KiCad drills",
            "KiCad Edge.Cuts",
            &outline,
            &drills,
            &[],
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "board-outline-drill-clearance");
    }

    /// Allow a drill a full unit inside the left edge with ample room for its keepout.
    #[test]
    fn board_outline_drill_clearance_allows_inset_hole() {
        let outline = region(vec![square(0.0, 0.0, 10.0, 10.0)]);
        let drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(1.0),
                crate::geometry::exact_real(5.0),
            ],
            diameter: crate::scalar::scalar("0.4"),
            net: None,
            plated: false,
        }];

        assert!(
            board_outline_drill_clearance(
                "KiCad drills",
                "KiCad Edge.Cuts",
                &outline,
                &drills,
                &[],
                &crate::scalar::scalar("0.25"),
                &crate::scalar::scalar("1.0e-9"),
            )
            .is_empty()
        );
    }

    /// Check the slightly inset binary64 control and the exact 0.45 tangent keepout at a zero
    /// area gate.
    #[test]
    fn board_outline_drill_clearance_allows_clearance_boundary_touch() {
        let outline = region(vec![square(0.0, 0.0, 10.0, 10.0)]);
        let drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.45),
                crate::geometry::exact_real(5.0),
            ],
            diameter: crate::scalar::scalar("0.4"),
            net: None,
            plated: false,
        }];

        let violations = board_outline_drill_clearance(
            "KiCad drills",
            "KiCad Edge.Cuts",
            &outline,
            &drills,
            &[],
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert!(violations.is_empty());

        let tangent = crate::scalar::scalar("0.45");
        assert!(
            crate::scalar::try_compare(&drills[0].location[0], &tangent)
                .unwrap()
                .is_gt()
        );
        let mut touching = drills;
        touching[0].location[0] = tangent;
        let at_contact = board_outline_drill_clearance(
            "KiCad drills",
            "KiCad Edge.Cuts",
            &outline,
            &touching,
            &[],
            &crate::scalar::scalar("0.25"),
            &crate::Scalar::zero(),
        );
        assert!(at_contact.is_empty(), "{at_contact:?}");
    }

    /// Preserve the offending center when the keepout extends roughly 0.001 past the board.
    #[test]
    fn board_outline_drill_clearance_flags_just_outside_clearance() {
        // A drill shifted slightly inside the clearance envelope should still
        // generate a concrete geometry violation.
        let outline = region(vec![square(0.0, 0.0, 10.0, 10.0)]);
        let drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.449),
                crate::geometry::exact_real(5.0),
            ],
            diameter: crate::scalar::scalar("0.4"),
            net: None,
            plated: false,
        }];

        let violations = board_outline_drill_clearance(
            "KiCad drills",
            "KiCad Edge.Cuts",
            &outline,
            &drills,
            &[],
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].locations, vec![[0.449, 5.0]]);
    }

    /// Keep both source labels on each of the board and sidecar hits near opposite edges.
    #[test]
    fn board_outline_drill_clearance_includes_all_drill_sources_in_label() {
        let outline = region(vec![square(0.0, 0.0, 10.0, 10.0)]);
        let board_drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(9.6),
                crate::geometry::exact_real(5.0),
            ],
            diameter: crate::scalar::scalar("0.4"),
            net: None,
            plated: false,
        }];
        let extra_drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.2),
                crate::geometry::exact_real(5.0),
            ],
            diameter: crate::scalar::scalar("0.4"),
            net: None,
            plated: false,
        }];

        let violations = board_outline_drill_clearance(
            "KiCad + Excellon drills",
            "KiCad Edge.Cuts",
            &outline,
            &board_drills,
            &extra_drills,
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 2);
        for violation in &violations {
            assert_eq!(
                violation.layers,
                vec![
                    "KiCad + Excellon drills".to_string(),
                    "KiCad Edge.Cuts".to_string()
                ]
            );
        }
        assert!(
            violations
                .iter()
                .any(|violation| violation.locations == vec![[0.2, 5.0]])
        );
        assert!(
            violations
                .iter()
                .any(|violation| violation.locations == vec![[9.6, 5.0]])
        );
    }

    /// A cap 0.0001 deep lies inside a rectangle of width 0.0001 and height 0.70. Require a
    /// hit at zero and none at 0.0001 square units.
    #[test]
    fn board_outline_drill_clearance_min_area_filters_tiny_penetration() {
        let outline = region(vec![square(0.0, 0.0, 10.0, 10.0)]);
        let drills = vec![DrillFeature {
            // The original control clears the edge even before area filtering.
            location: [
                crate::geometry::exact_real(0.3501),
                crate::geometry::exact_real(5.0),
            ],
            diameter: crate::scalar::scalar("0.2"),
            net: None,
            plated: false,
        }];

        let violations = board_outline_drill_clearance(
            "KiCad drills",
            "KiCad Edge.Cuts",
            &outline,
            &drills,
            &[],
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("1.0e-4"),
        );

        assert!(violations.is_empty());

        let mut penetrating = drills;
        penetrating[0].location[0] = crate::scalar::scalar("0.3499");
        let inspect = |limit: &str| {
            board_outline_drill_clearance(
                "KiCad drills",
                "KiCad Edge.Cuts",
                &outline,
                &penetrating,
                &[],
                &crate::scalar::scalar("0.25"),
                &crate::scalar::scalar(limit),
            )
        };
        let hits = inspect("0");
        assert_eq!(hits.len(), 1, "{hits:?}");
        assert_eq!(hits[0].check, "board-outline-drill-clearance");
        assert_eq!(hits[0].locations, [[0.3499, 5.0]]);
        assert!(!hits[0].polygons.is_empty());
        assert!(inspect("1.0e-4").is_empty());
    }

    /// Identify a right-edge intrusion using only the extra Excellon drill channel.
    #[test]
    fn board_outline_drill_clearance_includes_excellon_sidecar_drills() {
        let outline = region(vec![square(0.0, 0.0, 10.0, 10.0)]);
        let extra_drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(9.8),
                crate::geometry::exact_real(5.0),
            ],
            diameter: crate::scalar::scalar("0.4"),
            net: None,
            plated: false,
        }];

        let violations = board_outline_drill_clearance(
            "KiCad plus Excellon drills",
            "KiCad Edge.Cuts",
            &outline,
            &[],
            &extra_drills,
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].locations, vec![[9.8, 5.0]]);
    }

    /// A clockwise outline still exposes the same single left-edge intrusion.
    #[test]
    fn board_outline_drill_clearance_is_orientation_invariant() {
        let outline = region(vec![reversed_square(0.0, 0.0, 10.0, 10.0)]);
        let drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.4),
                crate::geometry::exact_real(5.0),
            ],
            diameter: crate::scalar::scalar("0.4"),
            net: None,
            plated: false,
        }];

        let violations = board_outline_drill_clearance(
            "KiCad drills",
            "KiCad Edge.Cuts",
            &outline,
            &drills,
            &[],
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
    }

    /// Return no edge findings with both drill channels empty.
    #[test]
    fn board_outline_drill_clearance_with_empty_drill_sources_is_noop() {
        let outline = region(vec![square(0.0, 0.0, 10.0, 10.0)]);

        let violations = board_outline_drill_clearance(
            "KiCad drills",
            "KiCad Edge.Cuts",
            &outline,
            &[],
            &[],
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert!(violations.is_empty());
    }

    /// Report two edge intrusions among three holes while allowing the centered hole.
    #[test]
    fn board_outline_drill_clearance_flags_each_hole_that_intrudes_clearance_band() {
        let outline = region(vec![square(0.0, 0.0, 10.0, 10.0)]);
        let board_drills = vec![
            DrillFeature {
                location: [
                    crate::geometry::exact_real(0.4),
                    crate::geometry::exact_real(2.5),
                ],
                diameter: crate::scalar::scalar("0.4"),
                net: None,
                plated: false,
            },
            DrillFeature {
                location: [
                    crate::geometry::exact_real(5.0),
                    crate::geometry::exact_real(5.0),
                ],
                diameter: crate::scalar::scalar("0.4"),
                net: None,
                plated: false,
            },
            DrillFeature {
                location: [
                    crate::geometry::exact_real(9.6),
                    crate::geometry::exact_real(5.0),
                ],
                diameter: crate::scalar::scalar("0.4"),
                net: None,
                plated: false,
            },
        ];

        let violations = board_outline_drill_clearance(
            "KiCad drills",
            "KiCad Edge.Cuts",
            &outline,
            &board_drills,
            &[],
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 2);
    }

    /// Flag a plated drill that crosses the board edge for castellation review.
    #[test]
    fn castellation_intent_reports_plated_hole_crossing_outline() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.1),
                crate::geometry::exact_real(5.0),
            ],
            diameter: crate::scalar::scalar("0.4"),
            net: Some("EDGE".to_string()),
            plated: true,
        }];

        let violations = castellation_intent(&board, &crate::scalar::scalar("1.0e-9"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "castellation-intent");
    }

    /// Ignore an inset plated drill and a nonplated hole cutting across the edge.
    #[test]
    fn castellation_intent_allows_inset_or_non_plated_holes() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.drills = vec![
            DrillFeature {
                location: [
                    crate::geometry::exact_real(1.0),
                    crate::geometry::exact_real(5.0),
                ],
                diameter: crate::scalar::scalar("0.4"),
                net: Some("PTH".to_string()),
                plated: true,
            },
            DrillFeature {
                location: [
                    crate::geometry::exact_real(0.1),
                    crate::geometry::exact_real(5.0),
                ],
                diameter: crate::scalar::scalar("0.4"),
                net: None,
                plated: false,
            },
        ];

        assert!(castellation_intent(&board, &crate::scalar::scalar("1.0e-9")).is_empty());
    }

    /// A plated edge drill of diameter 0.30 falls below the 0.50 castellation minimum.
    #[test]
    fn castellation_hole_readiness_reports_undersized_edge_hole() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.1),
                crate::geometry::exact_real(5.0),
            ],
            diameter: crate::scalar::scalar("0.3"),
            net: Some("EDGE".to_string()),
            plated: true,
        }];

        let violations = castellation_hole_readiness(
            &board,
            &crate::scalar::scalar("0.5"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "castellation-hole-readiness");
    }

    /// Clear a large edge drill and two smaller holes excluded by inset or lack of plating.
    #[test]
    fn castellation_hole_readiness_allows_large_inset_or_non_plated_holes() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.drills = vec![
            DrillFeature {
                location: [
                    crate::geometry::exact_real(0.1),
                    crate::geometry::exact_real(5.0),
                ],
                diameter: crate::scalar::scalar("0.6"),
                net: Some("EDGE".to_string()),
                plated: true,
            },
            DrillFeature {
                location: [
                    crate::geometry::exact_real(1.0),
                    crate::geometry::exact_real(5.0),
                ],
                diameter: crate::scalar::scalar("0.3"),
                net: Some("PTH".to_string()),
                plated: true,
            },
            DrillFeature {
                location: [
                    crate::geometry::exact_real(0.1),
                    crate::geometry::exact_real(4.0),
                ],
                diameter: crate::scalar::scalar("0.3"),
                net: None,
                plated: false,
            },
        ];

        assert!(
            castellation_hole_readiness(
                &board,
                &crate::scalar::scalar("0.5"),
                &crate::scalar::scalar("1.0e-9"),
            )
            .is_empty()
        );
    }

    /// Check three circular proxies for slots. Only the first pair falls below the 0.30
    /// spacing requirement.
    #[test]
    fn drill_spacing_flags_conservative_slot_keepouts() {
        let rectangular_slots = vec![
            DrillFeature {
                location: [
                    crate::geometry::exact_real(0.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("1.8"),
                net: None,
                plated: false,
            },
            DrillFeature {
                location: [
                    crate::geometry::exact_real(2.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("1.7"),
                net: None,
                plated: false,
            },
            DrillFeature {
                location: [
                    crate::geometry::exact_real(5.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("1.0"),
                net: None,
                plated: false,
            },
        ];

        let violations = drill_spacing(&rectangular_slots, &[], &crate::scalar::scalar("0.30"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "drill-spacing");
    }

    /// Report artwork and supplied drills separately while excluding a distant board hole.
    #[test]
    fn panelization_clearance_flags_copper_near_panel_features_and_stamp_holes() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: vec![copper_disc("SIG", CopperKind::Pad, [0.12, 0.0], 0.08)],
            drills: vec![DrillFeature {
                location: [
                    crate::geometry::exact_real(1.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.2"),
                net: None,
                plated: false,
            }],
            board_outline: None,
            panel_features: Some(polygons_to_profile(
                vec![line_polygon([0.0, -1.0], [0.0, 1.0], 0.05).unwrap()],
                Some(LayerMetadata {
                    name: "KiCad Panel".to_string(),
                }),
            )),
        };
        let extra_drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.2),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.2"),
            net: None,
            plated: false,
        }];

        let violations = panelization_clearance(
            &board,
            &extra_drills,
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 2);
    }

    /// Group the tab route and score in a single artwork warning.
    #[test]
    fn panelization_clearance_flags_copper_near_tab_route_and_v_score() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: vec![
                copper_disc("TAB", CopperKind::Pad, [0.0, 0.0], 0.08),
                copper_disc("VSCORE", CopperKind::Pad, [2.0, 0.0], 0.08),
            ],
            drills: Vec::new(),
            board_outline: None,
            panel_features: Some(polygons_to_profile(
                vec![
                    line_polygon([0.0, -1.0], [0.0, 1.0], 0.05).unwrap(),
                    line_polygon([2.0, -1.0], [2.0, 1.0], 0.05).unwrap(),
                ],
                Some(LayerMetadata {
                    name: "KiCad panel features".to_string(),
                }),
            )),
        };

        let violations = panelization_clearance(
            &board,
            &[],
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(
            violations[0].check, "panelization-clearance",
            "{:?}",
            violations[0].message
        );
    }

    /// Review supplied drills even on a board with no panel artwork.
    #[test]
    fn panelization_clearance_checks_sidecar_drills_without_panel_features() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: vec![copper_disc("SIG", CopperKind::Pad, [0.12, 0.0], 0.08)],
            drills: Vec::new(),
            board_outline: None,
            panel_features: None,
        };
        let sidecar_drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.2),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.2"),
            net: None,
            plated: false,
        }];

        let violations = panelization_clearance(
            &board,
            &sidecar_drills,
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(
            violations[0].check, "panelization-clearance",
            "{:?}",
            violations[0].message
        );
    }

    /// Retain the near copper among 800 remote features within the time limit.
    #[test]
    fn panelization_clearance_culls_large_sparse_copper_fields() {
        let mut copper = Vec::new();
        for index in 0..800 {
            copper.push(copper_disc(
                &format!("N{index}"),
                CopperKind::Pad,
                [10.0 + (index % 40) as f64 * 5.0, (index / 40) as f64 * 5.0],
                0.08,
            ));
        }
        copper.push(copper_disc("NEAR", CopperKind::Pad, [0.12, 0.0], 0.08));
        let board = BoardModel {
            source: "test".to_string(),
            copper,
            drills: Vec::new(),
            board_outline: None,
            panel_features: Some(polygons_to_profile(
                vec![line_polygon([0.0, -1.0], [0.0, 1.0], 0.05).unwrap()],
                Some(LayerMetadata {
                    name: "KiCad panel features".to_string(),
                }),
            )),
        };

        let start = std::time::Instant::now();
        let violations = panelization_clearance(
            &board,
            &[],
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            start.elapsed() < std::time::Duration::from_secs(2),
            "panelization clearance should avoid whole-board copper intersections"
        );
    }

    /// Copper alone supplies no panel obstruction.
    #[test]
    fn panelization_clearance_with_no_panel_blockers_is_noop() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: vec![copper_disc("SIG", CopperKind::Pad, [0.10, 0.0], 0.08)],
            drills: Vec::new(),
            board_outline: None,
            panel_features: None,
        };
        let violations = panelization_clearance(
            &board,
            &[],
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("1000.0"),
        );

        assert!(violations.is_empty());
    }

    /// Keep the group label and both separated holes regardless of plating.
    #[test]
    fn drills_to_region_preserves_metadata() {
        let holes = vec![
            DrillFeature {
                location: [
                    crate::geometry::exact_real(0.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.2"),
                net: None,
                plated: false,
            },
            DrillFeature {
                location: [
                    crate::geometry::exact_real(1.0),
                    crate::geometry::exact_real(1.0),
                ],
                diameter: crate::scalar::scalar("0.4"),
                net: None,
                plated: true,
            },
        ];

        let region = drills_to_region(&holes, "test panel drills", "test")
            .expect("test drill geometry should certify");

        assert_eq!(
            region.metadata().as_ref().unwrap().name,
            "test panel drills"
        );
        assert_eq!(region.try_to_multipolygon().unwrap().0.len(), 2);
    }

    /// Order the overlapping back and front layers and exclude remote inner copper.
    #[test]
    fn registration_tolerance_flags_close_features_on_different_layers() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: vec![
                copper_disc_on_layer("TOP", CopperKind::Pad, "F.Cu", [0.0, 0.0], 0.2),
                copper_disc_on_layer("BOT", CopperKind::Pad, "B.Cu", [0.3, 0.0], 0.2),
                copper_disc_on_layer("INNER", CopperKind::Pad, "In1.Cu", [2.0, 0.0], 0.2),
            ],
            drills: Vec::new(),
            board_outline: None,
            panel_features: None,
        };

        let violations = registration_tolerance(
            &board,
            &crate::scalar::scalar("0.15"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].layers, vec!["B.Cu", "F.Cu"]);
    }

    /// Find the added bottom neighbor among two sparse fields of 400 features.
    #[test]
    fn registration_tolerance_culls_large_sparse_layer_sets() {
        let mut copper = Vec::new();
        for index in 0..400 {
            let x = (index % 20) as f64 * 5.0;
            let y = (index / 20) as f64 * 5.0;
            copper.push(copper_disc_on_layer(
                &format!("F{index}"),
                CopperKind::Pad,
                "F.Cu",
                [x, y],
                0.2,
            ));
            copper.push(copper_disc_on_layer(
                &format!("B{index}"),
                CopperKind::Pad,
                "B.Cu",
                [x + 2.0, y + 2.0],
                0.2,
            ));
        }
        copper.push(copper_disc_on_layer(
            "B_NEAR",
            CopperKind::Pad,
            "B.Cu",
            [0.3, 0.0],
            0.2,
        ));
        let board = board_with_copper(copper);

        let start = std::time::Instant::now();
        let violations = registration_tolerance(
            &board,
            &crate::scalar::scalar("0.15"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            start.elapsed() < std::time::Duration::from_secs(2),
            "large sparse registration check should stay in the broad phase"
        );
    }

    /// Assign the nearby IPC ground net to an unassigned pad and verify coverage on the
    /// annotated board.
    #[test]
    fn ipc356_points_annotate_nearby_copper() {
        let mut board = BoardModel {
            source: "test".to_string(),
            copper: vec![CopperFeature {
                layer: "F.Cu".to_string(),
                net: None,
                kind: CopperKind::Pad,
                location: [crate::scalar::scalar("1"), crate::scalar::scalar("2")],
                region: polygons_to_profile(
                    vec![circle_polygon([1.0, 2.0], 0.5, 32)],
                    Some(LayerMetadata {
                        name: "feature".to_string(),
                    }),
                ),
            }],
            drills: Vec::new(),
            board_outline: None,
            panel_features: None,
        };
        let points = vec![Ipc356Point {
            net: "GND".to_string(),
            reference: Some("U1".to_string()),
            pin: Some("1".to_string()),
            location: [
                crate::geometry::exact_real(1.02),
                crate::geometry::exact_real(2.0),
            ],
            diameter: None,
            access_side: None,
            feature_type: None,
            soldermask: None,
        }];

        apply_ipc356_nets(&mut board, &points, &crate::scalar::scalar("0.1")).unwrap();

        assert_eq!(board.copper[0].net.as_deref(), Some("GND"));
        assert!(ipc356_coverage(&board, &points, &crate::scalar::scalar("0.1")).is_empty());
    }

    /// Recover both the net and exact 0.45 diameter of a nearby plated hole with no size
    /// recorded.
    #[test]
    fn ipc356_points_recover_missing_drill_net_and_diameter() {
        let mut board = BoardModel {
            source: "test".to_string(),
            copper: Vec::new(),
            drills: vec![DrillFeature {
                location: [
                    crate::geometry::exact_real(1.0),
                    crate::geometry::exact_real(2.0),
                ],
                diameter: crate::scalar::scalar("0.0"),
                net: None,
                plated: true,
            }],
            board_outline: None,
            panel_features: None,
        };
        let points = vec![Ipc356Point {
            net: "PWR".to_string(),
            reference: Some("TP1".to_string()),
            pin: None,
            location: [
                crate::geometry::exact_real(1.01),
                crate::geometry::exact_real(2.0),
            ],
            diameter: Some(crate::scalar::scalar("0.45")),
            access_side: None,
            feature_type: None,
            soldermask: None,
        }];

        apply_ipc356_nets(&mut board, &points, &crate::scalar::scalar("0.1")).unwrap();

        assert_eq!(board.drills[0].net.as_deref(), Some("PWR"));
        assert_eq!(board.drills[0].diameter, crate::scalar::scalar("0.45"));
    }

    /// Preserve the missing net and zero diameter when the only IPC point is remote.
    #[test]
    fn ipc356_points_do_not_copy_far_drill_diameter() {
        let mut board = BoardModel {
            source: "test".to_string(),
            copper: Vec::new(),
            drills: vec![DrillFeature {
                location: [
                    crate::geometry::exact_real(1.0),
                    crate::geometry::exact_real(2.0),
                ],
                diameter: crate::scalar::scalar("0.0"),
                net: None,
                plated: true,
            }],
            board_outline: None,
            panel_features: None,
        };
        let points = vec![Ipc356Point {
            net: "PWR".to_string(),
            reference: Some("TP1".to_string()),
            pin: None,
            location: [
                crate::geometry::exact_real(10.0),
                crate::geometry::exact_real(20.0),
            ],
            diameter: Some(crate::scalar::scalar("0.45")),
            access_side: None,
            feature_type: None,
            soldermask: None,
        }];

        apply_ipc356_nets(&mut board, &points, &crate::scalar::scalar("0.1")).unwrap();

        assert!(board.drills[0].net.is_none());
        assert_eq!(board.drills[0].diameter, 0.0);
    }

    /// Recover the local copper and drill nets and the missing drill diameter among 4,000
    /// remote features within two seconds.
    #[test]
    fn ipc356_annotation_culls_sparse_copper_and_drill_fields() {
        let mut board = BoardModel {
            source: "test".to_string(),
            copper: (0..2_000)
                .map(|index| {
                    copper_disc(
                        "NO_NET",
                        CopperKind::Pad,
                        [100.0 + index as f64 * 5.0, 0.0],
                        0.2,
                    )
                })
                .chain([CopperFeature {
                    layer: "F.Cu".to_string(),
                    net: None,
                    kind: CopperKind::Pad,
                    location: [crate::scalar::scalar("1"), crate::scalar::scalar("2")],
                    region: polygons_to_profile(
                        vec![circle_polygon([1.0, 2.0], 0.5, 32)],
                        Some(LayerMetadata {
                            name: "feature".to_string(),
                        }),
                    ),
                }])
                .collect(),
            drills: (0..2_000)
                .map(|index| DrillFeature {
                    location: [
                        crate::geometry::exact_real(100.0 + index as f64 * 5.0),
                        crate::geometry::exact_real(10.0),
                    ],
                    diameter: crate::scalar::scalar("0.2"),
                    net: None,
                    plated: true,
                })
                .chain([DrillFeature {
                    location: [
                        crate::geometry::exact_real(1.0),
                        crate::geometry::exact_real(3.0),
                    ],
                    diameter: crate::scalar::scalar("0.0"),
                    net: None,
                    plated: true,
                }])
                .collect(),
            board_outline: None,
            panel_features: None,
        };
        let points = vec![
            Ipc356Point {
                net: "GND".to_string(),
                reference: Some("U1".to_string()),
                pin: Some("1".to_string()),
                location: [
                    crate::geometry::exact_real(1.02),
                    crate::geometry::exact_real(2.0),
                ],
                diameter: None,
                access_side: None,
                feature_type: None,
                soldermask: None,
            },
            Ipc356Point {
                net: "PWR".to_string(),
                reference: Some("TP1".to_string()),
                pin: None,
                location: [
                    crate::geometry::exact_real(1.01),
                    crate::geometry::exact_real(3.0),
                ],
                diameter: Some(crate::scalar::scalar("0.45")),
                access_side: None,
                feature_type: None,
                soldermask: None,
            },
        ];

        let started = std::time::Instant::now();
        apply_ipc356_nets(&mut board, &points, &crate::scalar::scalar("0.1")).unwrap();

        assert_eq!(
            board.copper.last().and_then(|copper| copper.net.as_deref()),
            Some("GND")
        );
        assert_eq!(
            board.drills.last().and_then(|drill| drill.net.as_deref()),
            Some("PWR")
        );
        assert_eq!(
            board.drills.last().map(|drill| &drill.diameter),
            Some(&crate::scalar::scalar("0.45"))
        );
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "IPC-D-356 annotation should index sparse copper and drill fields"
        );
    }

    /// Identify the uncovered IPC record by reference and pin on a board without copper.
    #[test]
    fn ipc356_coverage_reports_missing_test_record_copper() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: Vec::new(),
            drills: Vec::new(),
            board_outline: None,
            panel_features: None,
        };
        let points = vec![Ipc356Point {
            net: "N/C".to_string(),
            reference: Some("J1".to_string()),
            pin: Some("2".to_string()),
            location: [
                crate::geometry::exact_real(10.0),
                crate::geometry::exact_real(20.0),
            ],
            diameter: None,
            access_side: None,
            feature_type: None,
            soldermask: None,
        }];

        let violations = ipc356_coverage(&board, &points, &crate::scalar::scalar("0.1"));

        assert_eq!(violations.len(), 1);
        assert!(violations[0].message.as_deref().unwrap().contains("J1.2"));
    }

    /// Match the nearby ground pad among 2,000 distant pads within the two-second fixture
    /// limit.
    #[test]
    fn ipc356_coverage_culls_sparse_copper_fields() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: (0..2_000)
                .map(|index| {
                    copper_disc(
                        "SIG",
                        CopperKind::Pad,
                        [100.0 + index as f64 * 5.0, 0.0],
                        0.2,
                    )
                })
                .chain([copper_disc("GND", CopperKind::Pad, [1.0, 2.0], 0.2)])
                .collect(),
            drills: Vec::new(),
            board_outline: None,
            panel_features: None,
        };
        let points = vec![Ipc356Point {
            net: "GND".to_string(),
            reference: Some("U1".to_string()),
            pin: Some("1".to_string()),
            location: [
                crate::geometry::exact_real(1.02),
                crate::geometry::exact_real(2.0),
            ],
            diameter: None,
            access_side: None,
            feature_type: None,
            soldermask: None,
        }];

        let started = std::time::Instant::now();
        let violations = ipc356_coverage(&board, &points, &crate::scalar::scalar("0.1"));

        assert!(violations.is_empty());
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "IPC-D-356 coverage should cull sparse copper fields by point index"
        );
    }

    /// Flag a nearby IPC diameter of 0.50 against a board drill of 0.30 at tolerance 0.05.
    #[test]
    fn ipc356_drill_diameter_reports_conflicting_drill_table_data() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: Vec::new(),
            drills: vec![DrillFeature {
                location: [
                    crate::geometry::exact_real(1.0),
                    crate::geometry::exact_real(2.0),
                ],
                diameter: crate::scalar::scalar("0.30"),
                net: Some("GND".to_string()),
                plated: true,
            }],
            board_outline: None,
            panel_features: None,
        };
        let points = vec![Ipc356Point {
            net: "GND".to_string(),
            reference: Some("V1".to_string()),
            pin: None,
            location: [
                crate::geometry::exact_real(1.01),
                crate::geometry::exact_real(2.0),
            ],
            diameter: Some(crate::scalar::scalar("0.50")),
            access_side: None,
            feature_type: None,
            soldermask: None,
        }];

        let violations = ipc356_drill_diameter(&board, &points, &crate::scalar::scalar("0.05"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "ipc356-drill-diameter");
    }

    /// Accept the nearby record when its diameter differs by only 0.01 within the 0.05
    /// tolerance.
    #[test]
    fn ipc356_drill_diameter_allows_matching_drills_within_tolerance() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: Vec::new(),
            drills: vec![DrillFeature {
                location: [
                    crate::geometry::exact_real(1.0),
                    crate::geometry::exact_real(2.0),
                ],
                diameter: crate::scalar::scalar("0.30"),
                net: Some("GND".to_string()),
                plated: true,
            }],
            board_outline: None,
            panel_features: None,
        };
        let points = vec![Ipc356Point {
            net: "GND".to_string(),
            reference: Some("V1".to_string()),
            pin: None,
            location: [
                crate::geometry::exact_real(1.01),
                crate::geometry::exact_real(2.0),
            ],
            diameter: Some(crate::scalar::scalar("0.31")),
            access_side: None,
            feature_type: None,
            soldermask: None,
        }];

        assert!(ipc356_drill_diameter(&board, &points, &crate::scalar::scalar("0.05")).is_empty());
    }

    /// Find one diameter discrepancy among 2,000 remote drills and a nearby plated hole within
    /// two seconds.
    #[test]
    fn ipc356_drill_diameter_culls_sparse_drill_fields() {
        let board = BoardModel {
            source: "test".to_string(),
            copper: Vec::new(),
            drills: (0..2_000)
                .map(|index| DrillFeature {
                    location: [
                        crate::geometry::exact_real(100.0 + index as f64 * 5.0),
                        crate::geometry::exact_real(0.0),
                    ],
                    diameter: crate::scalar::scalar("0.30"),
                    net: Some("GND".to_string()),
                    plated: true,
                })
                .chain([DrillFeature {
                    location: [
                        crate::geometry::exact_real(1.0),
                        crate::geometry::exact_real(2.0),
                    ],
                    diameter: crate::scalar::scalar("0.30"),
                    net: Some("GND".to_string()),
                    plated: true,
                }])
                .collect(),
            board_outline: None,
            panel_features: None,
        };
        let points = vec![Ipc356Point {
            net: "GND".to_string(),
            reference: Some("V1".to_string()),
            pin: None,
            location: [
                crate::geometry::exact_real(1.01),
                crate::geometry::exact_real(2.0),
            ],
            diameter: Some(crate::scalar::scalar("0.50")),
            access_side: None,
            feature_type: None,
            soldermask: None,
        }];

        let started = std::time::Instant::now();
        let violations = ipc356_drill_diameter(&board, &points, &crate::scalar::scalar("0.05"));

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "IPC-D-356 drill diameter comparison should index sparse drill fields"
        );
    }

    /// Place a front-layer pad with a half-unit radius at the given anchor.
    fn feature(net: &str, location: [f64; 2]) -> CopperFeature {
        copper_disc(net, CopperKind::Pad, location, 0.5)
    }

    /// Keep copper in fixture order on a board without holes, outline or panel data.
    fn board_with_copper(copper: Vec<CopperFeature>) -> BoardModel {
        BoardModel {
            source: "test".to_string(),
            copper,
            drills: Vec::new(),
            board_outline: None,
            panel_features: None,
        }
    }

    /// Supply only the requested outline, with no copper, drills or panel features.
    fn board_with_outline(outline: Polygon<f64>) -> BoardModel {
        BoardModel {
            source: "test".to_string(),
            copper: Vec::new(),
            drills: Vec::new(),
            board_outline: Some(region(vec![outline])),
            panel_features: None,
        }
    }

    /// Build the outline fixture from the supplied polygon list with outline metadata.
    fn region(polygons: Vec<Polygon<f64>>) -> PcbRegion {
        polygons_to_profile(
            polygons,
            Some(LayerMetadata {
                name: "outline".to_string(),
            }),
        )
    }

    /// Close an axis-aligned rectangle from the supplied binary64 corners without holes.
    fn square(min_x: f64, min_y: f64, max_x: f64, max_y: f64) -> Polygon<f64> {
        Polygon::new(
            LineString::from(vec![
                Coord { x: min_x, y: min_y },
                Coord { x: max_x, y: min_y },
                Coord { x: max_x, y: max_y },
                Coord { x: min_x, y: max_y },
                Coord { x: min_x, y: min_y },
            ]),
            Vec::new(),
        )
    }

    /// Traverse the axis-aligned rectangle clockwise to exercise reversed input winding.
    fn reversed_square(min_x: f64, min_y: f64, max_x: f64, max_y: f64) -> Polygon<f64> {
        Polygon::new(
            LineString::from(vec![
                Coord { x: min_x, y: min_y },
                Coord { x: min_x, y: max_y },
                Coord { x: max_x, y: max_y },
                Coord { x: max_x, y: min_y },
                Coord { x: min_x, y: min_y },
            ]),
            Vec::new(),
        )
    }

    /// Place a native disk on front copper with a 32-segment report outline.
    fn copper_disc(net: &str, kind: CopperKind, location: [f64; 2], radius: f64) -> CopperFeature {
        copper_disc_on_layer(net, kind, "F.Cu", location, radius)
    }

    /// Use the supplied binary64 center and radius for the native disk on the named layer.
    /// Only its report outline uses 32 segments.
    fn copper_disc_on_layer(
        net: &str,
        kind: CopperKind,
        layer: &str,
        location: [f64; 2],
        radius: f64,
    ) -> CopperFeature {
        CopperFeature {
            layer: layer.to_string(),
            net: Some(net.to_string()),
            kind,
            location: [
                crate::geometry::exact_real(location[0]),
                crate::geometry::exact_real(location[1]),
            ],
            region: polygons_to_profile(
                vec![circle_polygon(location, radius, 32)],
                Some(LayerMetadata {
                    name: "feature".to_string(),
                }),
            ),
        }
    }

    /// Leave the disk pad unassigned so it can serve as a fiducial candidate.
    /// The 32 segments describe its report outline.
    fn unnetted_copper_disc_on_layer(
        layer: &str,
        location: [f64; 2],
        radius: f64,
    ) -> CopperFeature {
        CopperFeature {
            layer: layer.to_string(),
            net: None,
            kind: CopperKind::Pad,
            location: [
                crate::geometry::exact_real(location[0]),
                crate::geometry::exact_real(location[1]),
            ],
            region: polygons_to_profile(
                vec![circle_polygon(location, radius, 32)],
                Some(LayerMetadata {
                    name: "fiducial".to_string(),
                }),
            ),
        }
    }

    /// Construct a front-layer segment fixture from its centerline and width.
    fn copper_line(
        net: &str,
        kind: CopperKind,
        start: [f64; 2],
        end: [f64; 2],
        width: f64,
    ) -> CopperFeature {
        copper_line_on_layer(net, kind, "F.Cu", start, end, width)
    }

    /// Build a supported test stroke on the requested layer with a binary64 midpoint anchor.
    fn copper_line_on_layer(
        net: &str,
        kind: CopperKind,
        layer: &str,
        start: [f64; 2],
        end: [f64; 2],
        width: f64,
    ) -> CopperFeature {
        CopperFeature {
            layer: layer.to_string(),
            net: Some(net.to_string()),
            kind,
            location: [
                crate::geometry::exact_real((start[0] + end[0]) / 2.0),
                crate::geometry::exact_real((start[1] + end[1]) / 2.0),
            ],
            region: polygons_to_profile(
                vec![line_polygon(start, end, width).unwrap()],
                Some(LayerMetadata {
                    name: "feature".to_string(),
                }),
            ),
        }
    }

    /// Attach the rectangle to one net and layer, with its binary64 center as the report anchor.
    fn copper_rect(
        net: &str,
        kind: CopperKind,
        layer: &str,
        min_x: f64,
        min_y: f64,
        max_x: f64,
        max_y: f64,
    ) -> CopperFeature {
        CopperFeature {
            layer: layer.to_string(),
            net: Some(net.to_string()),
            kind,
            location: [
                crate::geometry::exact_real((min_x + max_x) / 2.0),
                crate::geometry::exact_real((min_y + max_y) / 2.0),
            ],
            region: polygons_to_profile(
                vec![square(min_x, min_y, max_x, max_y)],
                Some(LayerMetadata {
                    name: "feature".to_string(),
                }),
            ),
        }
    }

    /// Place sixteen differently named pads on a four-by-four grid at half-unit pitch.
    fn dense_pad_cluster() -> Vec<CopperFeature> {
        let mut copper = Vec::new();
        for x in 0..4 {
            for y in 0..4 {
                copper.push(copper_disc(
                    &format!("BGA_{x}_{y}"),
                    CopperKind::Pad,
                    [x as f64 * 0.5, y as f64 * 0.5],
                    0.12,
                ));
            }
        }
        copper
    }
}
