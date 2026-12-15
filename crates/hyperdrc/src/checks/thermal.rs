//! Thermal and heat-spreading readiness checks.
//!
//! These screens use selected KiCad copper, authored anchors, drill
//! records and net names. They cannot infer temperature, cooling,
//! connection intent or actual heat flow. Native queries run under
//! STRICT. Missing certificates block the affected review. Shared solver
//! exhaustion rejects the whole check. A grid can still admit every pair.

use super::board::{looks_ground_net, looks_high_current_net, selected_copper_features};
use super::drill::keepout::{DiskReview, mechanical_drills};
use super::spatial::NativeRegionSpatialIndex;
use super::{geometry_result_for_check, intersection_for_check, offset_for_check};
use crate::geometry::multipolygon_to_shapes_scalar;
use crate::kicad::{BoardModel, CopperFeature, CopperKind, DrillFeature};
use crate::report::{Severity, Violation};
use crate::{PcbGeometryUncertainty, PcbRegion, PcbRegionExt, Scalar};

mod copper_area;
mod vias;
/// Review authored zone center proximity as a placement proxy.
pub use copper_area::thermal_copper_area_readiness;
/// Review the number and spread of matched via records per power zone.
pub use vias::{thermal_via_distribution_readiness, thermal_via_readiness};

/// Accumulate independent warnings and failed queries in encounter
/// order. A global error or shared budget denial invalidates the batch.
fn review(
    board: &BoardModel,
    check: &str,
    body: impl FnOnce(&mut Vec<Violation>) -> Result<(), PcbGeometryUncertainty>,
) -> Vec<Violation> {
    crate::checks::run_geometry_check(check, &[&board.source], || {
        crate::operations::evaluate(check, Some(&board.source), || {
            let mut findings = Vec::new();
            body(&mut findings)?;
            Ok(findings)
        })
    })
}

/// Keep a failed Boolean or checked query at its position in the report.
fn record<T>(findings: &mut Vec<Violation>, result: Result<T, Box<Violation>>) -> Option<T> {
    match result {
        Ok(value) => Some(value),
        Err(failure) => {
            findings.push(*failure);
            None
        }
    }
}

/// Warn on each pad or via with a known net whose regularized overlap
/// with a same-net zone on its layer has a component strictly above
/// `min_area`. An empty selection includes every layer. Report both
/// anchors and every qualifying overlap component. Pure contact is
/// insufficient. The warning cannot distinguish relief from direct ties.
pub fn thermal_relief_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    min_area: &Scalar,
) -> Vec<Violation> {
    const CHECK: &str = "thermal-relief-readiness";
    review(board, CHECK, |findings| {
        let features = selected_copper_features(board, selected_layers);
        let zones: Vec<_> = features
            .iter()
            .copied()
            .filter(|f| f.kind == CopperKind::Zone)
            .collect();
        let index = NativeRegionSpatialIndex::new(zones.iter().map(|f| &f.region), &Scalar::zero());
        let mut candidates = 0;
        for anchor in features
            .into_iter()
            .filter(|f| matches!(f.kind, CopperKind::Pad | CopperKind::Via) && f.net.is_some())
        {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            let nearby = index.candidates_near_by_axis(&anchor.region, &Scalar::zero());
            candidates += nearby.len();
            for zone in nearby
                .into_iter()
                .map(|i| zones[i])
                .filter(|z| z.net == anchor.net && z.layer == anchor.layer)
            {
                let Some(overlap) = record(
                    findings,
                    intersection_for_check(
                        &anchor.region,
                        &zone.region,
                        CHECK,
                        vec![anchor.layer.clone()],
                    ),
                ) else {
                    continue;
                };
                let result = pair_finding(anchor, zone, &overlap, min_area, None);
                if let Some(Some(hit)) =
                    geometry_result_for_check(result, CHECK, &[&anchor.layer], findings)
                {
                    findings.push(hit);
                }
            }
        }
        log::trace!(
            "{CHECK} source={} zones={} zone_buckets={} candidate_zones={candidates} violations={}",
            board.source,
            zones.len(),
            index.bucket_count(),
            findings.len()
        );
        Ok(())
    })
}

/// Warn for likely high-current or ground pads without intersecting
/// same-net via copper on the same selected layer. Require a nonempty
/// axis-aligned envelope whose shorter span reaches `minimum_pad_dimension`
/// and whose longer span is at most three times the shorter. An empty
/// selection includes every layer. A proved overlap establishes support
/// even after another candidate fails. Boundary contact alone does not.
pub fn thermal_pad_via_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    minimum_pad_dimension: &Scalar,
) -> Vec<Violation> {
    const CHECK: &str = "thermal-pad-via-readiness";
    review(board, CHECK, |findings| {
        let features = selected_copper_features(board, selected_layers);
        let vias: Vec<_> = features
            .iter()
            .copied()
            .filter(|f| f.kind == CopperKind::Via)
            .collect();
        let index = NativeRegionSpatialIndex::new(vias.iter().map(|f| &f.region), &Scalar::zero());
        let mut candidates = 0;
        let mut tested = 0;
        for pad in features.into_iter().filter(|f| f.kind == CopperKind::Pad) {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            let Some(net) = pad
                .net
                .as_deref()
                .filter(|n| looks_ground_net(n) || looks_high_current_net(n))
            else {
                continue;
            };
            if geometry_result_for_check(
                eligible_pad(&pad.region, minimum_pad_dimension),
                CHECK,
                &[&pad.layer],
                findings,
            ) != Some(true)
            {
                continue;
            }
            let nearby = index.candidates_near_by_axis(&pad.region, &Scalar::zero());
            candidates += nearby.len();
            let applicable = nearby
                .into_iter()
                .map(|i| vias[i])
                .filter(|via| via.layer == pad.layer && via.net == pad.net);
            let supported = super::measurements::any_match(applicable, |via| {
                tested += 1;
                let overlap = intersection_for_check(
                    &via.region,
                    &pad.region,
                    CHECK,
                    vec![pad.layer.clone()],
                )?;
                Ok(!super::is_empty_for_check(
                    &overlap,
                    CHECK,
                    vec![pad.layer.clone()],
                )?)
            });
            if record(findings, supported) != Some(false) {
                continue;
            }
            let Some(location) =
                geometry_result_for_check(pad.try_location_f64(), CHECK, &[&pad.layer], findings)
            else {
                continue;
            };
            findings.push(Violation::new(
                CHECK,
                Severity::Warning,
                vec![pad.layer.clone()],
                None,
                Vec::new(),
                vec![location],
                Some(format!("large likely thermal pad on net {net:?} has no parsed same-net via in pad; review exposed-pad thermal via array, fill, tent, and solder-voiding intent")),
            ));
        }
        log::trace!(
            "{CHECK} source={} vias={} via_buckets={} candidate_vias={candidates} exact_via_checks={tested} violations={}",
            board.source,
            vias.len(),
            index.bucket_count(),
            findings.len()
        );
        debug_assert!(tested <= candidates);
        Ok(())
    })
}

/// Check both inclusive size limits by multiplication on positive
/// native spans. An empty region has no pad dimensions.
fn eligible_pad(region: &PcbRegion, minimum: &Scalar) -> Result<bool, PcbGeometryUncertainty> {
    let Some((short, long)) = super::measurements::bounding_dimensions(region)? else {
        return Ok(false);
    };
    Ok(crate::scalar::try_compare(&short, minimum)?.is_ge()
        && crate::scalar::try_compare(&short, &Scalar::zero())?.is_gt()
        && crate::scalar::try_compare(&long, &(short * Scalar::from(3)))?.is_le())
}

/// For each likely hot pad or zone, screen selected same-layer neighbors
/// outside its net, excluding ground. An empty selection includes all layers.
/// Warn for overlap components above `min_area` after offset by `spacing`
/// or for original boundary distance at most `spacing` when none qualify.
/// Two hot features may each be reviewed as the source of a warning.
pub fn hot_component_spacing_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    spacing: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    const CHECK: &str = "hot-component-spacing-readiness";
    review(board, CHECK, |findings| {
        let features = selected_copper_features(board, selected_layers);
        let index = NativeRegionSpatialIndex::new(features.iter().map(|f| &f.region), spacing);
        let mut candidates = 0;
        let mut tested = 0;
        for &hot in features.iter().filter(|f| {
            matches!(f.kind, CopperKind::Pad | CopperKind::Zone)
                && f.net.as_deref().is_some_and(looks_hot_component_net)
        }) {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            let nearby = index.candidates_near_by_axis(&hot.region, spacing);
            candidates += nearby.len();
            let mut selected = nearby
                .into_iter()
                .map(|i| features[i])
                .filter(|f| {
                    f.layer == hot.layer
                        && f.net != hot.net
                        && !f.net.as_deref().is_some_and(looks_ground_net)
                })
                .peekable();
            if selected.peek().is_none() {
                continue;
            }
            let Some(expanded) = record(
                findings,
                offset_for_check(&hot.region, spacing.clone(), CHECK, vec![hot.layer.clone()]),
            ) else {
                continue;
            };
            for neighbor in selected {
                tested += 1;
                let Some(overlap) = record(
                    findings,
                    intersection_for_check(
                        &expanded,
                        &neighbor.region,
                        CHECK,
                        vec![hot.layer.clone()],
                    ),
                ) else {
                    continue;
                };
                let result = pair_finding(hot, neighbor, &overlap, min_area, Some(spacing));
                if let Some(Some(hit)) =
                    geometry_result_for_check(result, CHECK, &[&hot.layer], findings)
                {
                    findings.push(hit);
                }
            }
        }
        log::trace!(
            "{CHECK} source={} buckets={} candidate_pairs={candidates} exact_pairs={tested} violations={}",
            board.source,
            index.bucket_count(),
            findings.len()
        );
        debug_assert!(tested <= candidates);
        Ok(())
    })
}

/// Apply strict component area filtering, then the inclusive boundary
/// fallback only for spacing. Delay marker conversion until a hit.
fn pair_finding(
    anchor: &CopperFeature,
    neighbor: &CopperFeature,
    overlap: &PcbRegion,
    min_area: &Scalar,
    spacing: Option<&Scalar>,
) -> Result<Option<Violation>, PcbGeometryUncertainty> {
    let shapes = multipolygon_to_shapes_scalar(&overlap.try_to_multipolygon()?, min_area)?;
    if shapes.is_empty() {
        let Some(limit) = spacing else {
            return Ok(None);
        };
        if !super::distance::region_boundaries_within(&anchor.region, &neighbor.region, limit)? {
            return Ok(None);
        }
    }
    let (check, message) = match spacing {
        None => (
            "thermal-relief-readiness",
            format!(
                "same-net {:?} copper intersects a copper zone; confirm thermal relief or intentional direct plane connection",
                anchor.kind
            ),
        ),
        Some(limit) => (
            "hot-component-spacing-readiness",
            format!(
                "likely hot feature {:?} is within thermal spacing {limit:.6} of neighboring net {:?}; review heat spreading, derating, and component placement",
                anchor.net, neighbor.net
            ),
        ),
    };
    Ok(Some(Violation::new(
        check,
        Severity::Warning,
        vec![anchor.layer.clone()],
        None,
        shapes,
        vec![anchor.try_location_f64()?, neighbor.try_location_f64()?],
        Some(message),
    )))
}

/// Compare selected copper on likely hot nets with board and sidecar
/// non-plated holes expanded by `keepout`. Report components above
/// `min_area` or exact boundary contact when none qualify. A failed
/// query stays uncertain. This geometric screen cannot prove heat flow
/// or hardware clearance for unmodeled objects.
pub fn thermal_mechanical_keepout_readiness(
    board: &BoardModel,
    extra_drills: &[DrillFeature],
    selected_layers: &[String],
    keepout: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    let drills = mechanical_drills(board, extra_drills);
    let hot = selected_copper_features(board, selected_layers)
        .into_iter()
        .filter(|f| f.net.as_deref().is_some_and(looks_hot_component_net))
        .collect::<Vec<_>>();
    DiskReview::Thermal.review(board, &drills, &hot, keepout, min_area)
}

/// Recognize power rails and thermal-pad or regulator name fragments.
/// Matching is ASCII case insensitive and does not establish power loss.
fn looks_thermal_or_power_net(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    let tokens = [
        "THERM", "THERMAL", "PAD", "EPAD", "HEAT", "HEATER", "LED", "REG", "FET", "MOSFET", "BUCK",
        "LDO",
    ];

    looks_high_current_net(net) || tokens.iter().any(|token| normalized.contains(token))
}

/// Include switching and motor-drive names alongside likely high-current
/// nets. Any matching substring is sufficient to request a review.
fn looks_hot_component_net(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    let tokens = [
        "THERM", "THERMAL", "HEAT", "HEATER", "LED", "REG", "FET", "MOSFET", "BUCK", "BOOST", "SW",
        "PHASE", "MOTOR", "DRV", "DRIVE", "LDO",
    ];

    looks_high_current_net(net) || tokens.iter().any(|token| normalized.contains(token))
}

/// Check threshold behavior, layer selection and sparse-board scheduling.
#[cfg(test)]
mod tests {
    use crate::LayerMetadata;
    use crate::geometry::{circle_polygon, polygons_to_profile, rect_polygon};
    use crate::kicad::{BoardModel, CopperFeature, CopperKind, DrillFeature};

    use super::{
        hot_component_spacing_readiness, thermal_copper_area_readiness,
        thermal_mechanical_keepout_readiness, thermal_pad_via_readiness, thermal_relief_readiness,
        thermal_via_distribution_readiness, thermal_via_readiness,
    };

    /// Flag two VOUT vias a quarter unit apart under a unit spread requirement.
    #[test]
    fn thermal_via_distribution_reports_clustered_via_array() {
        let board = board_with_copper(vec![
            copper_rect("VOUT", CopperKind::Zone, "F.Cu", -1.0, -1.0, 3.0, 1.0),
            copper_disc("VOUT", CopperKind::Via, [0.0, 0.0], 0.20),
            copper_disc("VOUT", CopperKind::Via, [0.25, 0.0], 0.20),
        ]);

        let violations = thermal_via_distribution_readiness(
            &board,
            &[],
            2,
            &crate::scalar::scalar("1.0"),
            &crate::scalar::scalar("0.10"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "thermal-via-distribution-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("heat spreading"))
        );
    }

    /// Accept sufficient separation and defer a lone via to count review.
    #[test]
    fn thermal_via_distribution_allows_wide_or_sparse_vias() {
        let wide = board_with_copper(vec![
            copper_rect("VOUT", CopperKind::Zone, "F.Cu", -1.0, -1.0, 3.0, 1.0),
            copper_disc("VOUT", CopperKind::Via, [0.0, 0.0], 0.20),
            copper_disc("VOUT", CopperKind::Via, [1.5, 0.0], 0.20),
        ]);
        let sparse = board_with_copper(vec![
            copper_rect("VOUT", CopperKind::Zone, "F.Cu", -1.0, -1.0, 3.0, 1.0),
            copper_disc("VOUT", CopperKind::Via, [0.0, 0.0], 0.20),
        ]);

        assert!(
            thermal_via_distribution_readiness(
                &wide,
                &[],
                2,
                &crate::scalar::scalar("1.0"),
                &crate::scalar::scalar("0.10")
            )
            .is_empty()
        );
        assert!(
            thermal_via_distribution_readiness(
                &sparse,
                &[],
                2,
                &crate::scalar::scalar("1.0"),
                &crate::scalar::scalar("0.10")
            )
            .is_empty()
        );
    }

    /// Restrict the distribution warning to the selected back layer.
    #[test]
    fn thermal_via_distribution_respects_selected_layers() {
        let board = board_with_copper(vec![
            copper_rect("VOUT", CopperKind::Zone, "B.Cu", -1.0, -1.0, 3.0, 1.0),
            copper_disc_on_layer("VOUT", CopperKind::Via, "B.Cu", [0.0, 0.0], 0.20),
            copper_disc_on_layer("VOUT", CopperKind::Via, "B.Cu", [0.25, 0.0], 0.20),
        ]);

        assert!(
            thermal_via_distribution_readiness(
                &board,
                &["F.Cu".to_string()],
                2,
                &crate::scalar::scalar("1.0"),
                &crate::scalar::scalar("0.10")
            )
            .is_empty()
        );
        assert_eq!(
            thermal_via_distribution_readiness(
                &board,
                &["B.Cu".to_string()],
                2,
                &crate::scalar::scalar("1.0"),
                &crate::scalar::scalar("0.10")
            )
            .len(),
            1
        );
    }

    /// Bound the time to measure a dense field of two thousand centers.
    #[test]
    fn thermal_via_distribution_handles_large_clustered_via_fields() {
        let mut copper = vec![copper_rect(
            "VOUT",
            CopperKind::Zone,
            "F.Cu",
            -2.0,
            -2.0,
            2.0,
            2.0,
        )];
        copper.extend((0..2_000).map(|index| {
            copper_disc(
                "VOUT",
                CopperKind::Via,
                [(index % 50) as f64 * 0.02, (index / 50) as f64 * 0.02],
                0.01,
            )
        }));
        let board = board_with_copper(copper);

        let started = std::time::Instant::now();
        let violations = thermal_via_distribution_readiness(
            &board,
            &[],
            2,
            &crate::scalar::scalar("5.0"),
            &crate::scalar::scalar("0.0"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "thermal-via distribution should use hull diameter instead of all-pairs spread"
        );
    }

    /// Cull two thousand distant vias while retaining the local pair.
    #[test]
    fn thermal_via_distribution_culls_sparse_via_fields_per_zone() {
        let mut copper = (0..2_000)
            .map(|index| {
                let x = 100.0 + (index % 100) as f64 * 3.0;
                let y = (index / 100) as f64 * 3.0;
                copper_disc("VOUT", CopperKind::Via, [x, y], 0.02)
            })
            .collect::<Vec<_>>();
        copper.push(copper_rect(
            "VOUT",
            CopperKind::Zone,
            "F.Cu",
            -1.0,
            -1.0,
            1.0,
            1.0,
        ));
        copper.push(copper_disc("VOUT", CopperKind::Via, [0.0, 0.0], 0.20));
        copper.push(copper_disc("VOUT", CopperKind::Via, [0.25, 0.0], 0.20));
        let board = board_with_copper(copper);

        let started = std::time::Instant::now();
        let violations = thermal_via_distribution_readiness(
            &board,
            &[],
            2,
            &crate::scalar::scalar("1.0"),
            &crate::scalar::scalar("0.10"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "thermal-via distribution should index sparse via fields before exact zone anchoring"
        );
    }

    /// Request relief review for positive GND pad and zone overlap.
    #[test]
    fn thermal_relief_readiness_reports_pad_embedded_in_same_net_zone() {
        let board = board_with_copper(vec![
            copper_disc("GND", CopperKind::Pad, [0.0, 0.0], 0.5),
            copper_rect("GND", CopperKind::Zone, "F.Cu", -1.0, -1.0, 1.0, 1.0),
        ]);

        let violations = thermal_relief_readiness(&board, &[], &crate::scalar::scalar("1.0e-9"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "thermal-relief-readiness");
    }

    /// Keep only the same-layer overlap among distant and stacked zones.
    #[test]
    fn thermal_relief_readiness_culls_sparse_zone_fields() {
        let mut copper = sparse_rects("GND", CopperKind::Zone, 2_000, 100.0);
        copper.push(copper_disc("GND", CopperKind::Pad, [0.0, 0.0], 0.5));
        copper.push(copper_rect(
            "GND",
            CopperKind::Zone,
            "F.Cu",
            -1.0,
            -1.0,
            1.0,
            1.0,
        ));
        copper.push(copper_rect(
            "GND",
            CopperKind::Zone,
            "B.Cu",
            -1.0,
            -1.0,
            1.0,
            1.0,
        ));
        let board = board_with_copper(copper);

        let started = std::time::Instant::now();
        let violations = thermal_relief_readiness(&board, &[], &crate::scalar::scalar("1.0e-9"));

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "thermal relief should index sparse same-layer zones before exact intersection"
        );
    }

    /// Warn when a VDD_3V3 zone misses its via count.
    #[test]
    fn thermal_via_readiness_reports_power_zone_with_too_few_vias() {
        let board = board_with_copper(vec![copper_rect(
            "VDD_3V3",
            CopperKind::Zone,
            "F.Cu",
            -1.0,
            -1.0,
            1.0,
            1.0,
        )]);

        let violations = thermal_via_readiness(&board, &[], 2, &crate::scalar::scalar("0.10"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "thermal-via-readiness");
    }

    /// Exclude distant records before testing power-zone membership.
    #[test]
    fn thermal_via_readiness_culls_sparse_via_fields_per_zone() {
        let mut copper = (0..2_000)
            .map(|index| {
                let x = 100.0 + (index % 100) as f64 * 3.0;
                let y = (index / 100) as f64 * 3.0;
                copper_disc("VDD_3V3", CopperKind::Via, [x, y], 0.02)
            })
            .collect::<Vec<_>>();
        copper.push(copper_rect(
            "VDD_3V3",
            CopperKind::Zone,
            "F.Cu",
            -1.0,
            -1.0,
            1.0,
            1.0,
        ));
        let board = board_with_copper(copper);

        let started = std::time::Instant::now();
        let violations = thermal_via_readiness(&board, &[], 2, &crate::scalar::scalar("0.10"));

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "thermal-via readiness should index sparse via fields before exact zone anchoring"
        );
    }

    /// Report a large ground pad with no same-net via copper.
    #[test]
    fn thermal_pad_via_readiness_reports_large_power_or_ground_pads_without_vias() {
        let board = board_with_copper(vec![copper_rect(
            "GND",
            CopperKind::Pad,
            "F.Cu",
            -1.5,
            -1.5,
            1.5,
            1.5,
        )]);

        let violations = thermal_pad_via_readiness(&board, &[], &crate::scalar::scalar("2.0"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "thermal-pad-via-readiness");
    }

    /// Remote vias cannot supply the missing ground-pad overlap.
    #[test]
    fn thermal_pad_via_readiness_culls_sparse_via_fields() {
        let mut copper = (0..2_000)
            .map(|index| {
                let x = 100.0 + (index % 100) as f64 * 3.0;
                let y = (index / 100) as f64 * 3.0;
                copper_disc("GND", CopperKind::Via, [x, y], 0.20)
            })
            .collect::<Vec<_>>();
        copper.push(copper_rect(
            "GND",
            CopperKind::Pad,
            "F.Cu",
            -1.5,
            -1.5,
            1.5,
            1.5,
        ));
        let board = board_with_copper(copper);

        let started = std::time::Instant::now();
        let violations = thermal_pad_via_readiness(&board, &[], &crate::scalar::scalar("2.0"));

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "thermal-pad via should index sparse via fields before exact pad overlap review"
        );
    }

    /// Warn when VOUT lacks a zone center within the search radius.
    #[test]
    fn thermal_copper_area_readiness_reports_power_feature_without_nearby_zone() {
        let board = board_with_copper(vec![
            copper_disc("VOUT", CopperKind::Pad, [0.0, 0.0], 0.30),
            copper_rect("VOUT", CopperKind::Zone, "F.Cu", 5.0, 0.0, 7.0, 2.0),
        ]);

        let violations = thermal_copper_area_readiness(&board, &[], &crate::scalar::scalar("2.0"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "thermal-copper-area-readiness");
    }

    /// Find the nearby same-layer zone in a sparse field.
    #[test]
    fn thermal_copper_area_readiness_culls_sparse_zone_fields() {
        let mut copper = sparse_rects("VOUT", CopperKind::Zone, 2_000, 100.0);
        copper.push(copper_disc("VOUT", CopperKind::Pad, [0.0, 0.0], 0.30));
        copper.push(copper_rect(
            "VOUT",
            CopperKind::Zone,
            "F.Cu",
            0.8,
            -0.5,
            1.8,
            0.5,
        ));
        copper.push(copper_rect(
            "VOUT",
            CopperKind::Zone,
            "B.Cu",
            0.8,
            -0.5,
            1.8,
            0.5,
        ));
        let board = board_with_copper(copper);

        assert!(
            thermal_copper_area_readiness(&board, &[], &crate::scalar::scalar("2.0")).is_empty()
        );
    }

    /// Flag the sensor inside the LED pad’s 0.3 spacing band.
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
    }

    /// Exclude distant and other-layer sensors from the spacing report.
    #[test]
    fn hot_component_spacing_readiness_culls_sparse_neighbors() {
        let mut copper = sparse_rects("SENSOR", CopperKind::Pad, 2_000, 100.0);
        copper.push(copper_rect(
            "LED_PWR",
            CopperKind::Pad,
            "F.Cu",
            0.0,
            0.0,
            1.0,
            1.0,
        ));
        copper.push(copper_rect(
            "SENSOR_NEAR",
            CopperKind::Pad,
            "F.Cu",
            1.2,
            0.0,
            2.0,
            1.0,
        ));
        copper.push(copper_rect(
            "SENSOR_OTHER_LAYER",
            CopperKind::Pad,
            "B.Cu",
            1.2,
            0.0,
            2.0,
            1.0,
        ));
        let board = board_with_copper(copper);

        let violations = hot_component_spacing_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.3"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert!(violations[0].message.as_ref().is_some_and(|message| {
            message.contains("SENSOR_NEAR") && !message.contains("SENSOR_OTHER_LAYER")
        }));
    }

    /// Detect a heater pad inside the expanded non-plated drill radius.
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
    }

    /// Retain the near heater while culling seven hundred distant pads.
    #[test]
    fn thermal_mechanical_keepout_culls_large_sparse_hot_fields() {
        let mut copper = Vec::new();
        for index in 0..700 {
            let x = 10.0 + (index % 35) as f64 * 4.0;
            let y = (index / 35) as f64 * 4.0;
            copper.push(copper_rect(
                &format!("HEATER_{index}"),
                CopperKind::Pad,
                "F.Cu",
                x,
                y,
                x + 0.5,
                y + 0.5,
            ));
        }
        copper.push(copper_rect(
            "HEATER_NEAR",
            CopperKind::Pad,
            "F.Cu",
            0.0,
            0.0,
            1.0,
            1.0,
        ));
        let mut board = board_with_copper(copper);
        board.drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(1.4),
                crate::geometry::exact_real(0.5),
            ],
            diameter: crate::scalar::scalar("0.8"),
            net: None,
            plated: false,
        }];

        let start = std::time::Instant::now();
        let violations = thermal_mechanical_keepout_readiness(
            &board,
            &[],
            &[],
            &crate::scalar::scalar("0.2"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            start.elapsed() < std::time::Duration::from_secs(2),
            "mechanical keepout checks should cull distant hot features"
        );
    }

    /// Isolate the supplied copper from drills, outlines and panel geometry.
    fn board_with_copper(copper: Vec<CopperFeature>) -> BoardModel {
        BoardModel {
            source: "test".to_string(),
            copper,
            drills: Vec::new(),
            board_outline: None,
            panel_features: None,
        }
    }

    /// Build a centered axis-aligned fixture from opposite box corners.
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
                vec![rect_polygon(
                    [(min_x + max_x) / 2.0, (min_y + max_y) / 2.0],
                    [max_x - min_x, max_y - min_y],
                    0.0,
                )],
                Some(LayerMetadata {
                    name: "test rect".to_string(),
                }),
            ),
        }
    }

    /// Use the front layer for a polygonal disc with the given diameter.
    fn copper_disc(
        net: &str,
        kind: CopperKind,
        location: [f64; 2],
        diameter: f64,
    ) -> CopperFeature {
        copper_disc_on_layer(net, kind, "F.Cu", location, diameter)
    }

    /// Keep the authored center alongside a 32-edge disc proxy on the chosen layer.
    fn copper_disc_on_layer(
        net: &str,
        kind: CopperKind,
        layer: &str,
        location: [f64; 2],
        diameter: f64,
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
                vec![circle_polygon(location, diameter / 2.0, 32)],
                Some(LayerMetadata {
                    name: "test disc".to_string(),
                }),
            ),
        }
    }

    /// Lay out half-unit squares in rows of at most a hundred named nets.
    fn sparse_rects(
        prefix: &str,
        kind: CopperKind,
        count: usize,
        offset_x: f64,
    ) -> Vec<CopperFeature> {
        (0..count)
            .map(|index| {
                let x = offset_x + (index % 100) as f64 * 3.0;
                let y = (index / 100) as f64 * 3.0;
                copper_rect(
                    &format!("{prefix}_{index}"),
                    kind,
                    "F.Cu",
                    x,
                    y,
                    x + 0.5,
                    y + 0.5,
                )
            })
            .collect()
    }
}
