//! High-voltage, ESD, and protective-interface readiness checks.
//!
//! These checks use parsed KiCad copper, board outline geometry, and net-name
//! heuristics to flag geometry that usually needs safety, surge, or system-ESD
//! review before a production release.
//!
//! Reliability note: high-voltage and ESD intent from net names is suspect for
//! isolated domains, chassis strategies, and untranslated safety rules. Verify
//! against creepage/clearance standards and the system grounding design.

use super::board::{
    looks_chassis_net, looks_connector_edge_rate_net, looks_ground_net, looks_high_voltage_net,
    selected_copper_features,
};
use super::copper_pairs::PairRule;
use super::distance::region_boundary_distance;
use super::measurements::{any_match, points_within_radius};
use super::outline::{axis_aligned_outline_rect, feature_bounds_inside_rect_margin};
use super::spatial::{NativePointSpatialIndex, native_radius_upper};
use super::{difference_for_check, offset_for_check, record_result, review_board, review_finding};
use crate::geometry::multipolygon_to_shapes_scalar;
use crate::kicad::BoardModel;
use crate::report::{Severity, Violation};
use crate::{PcbRegionExt, Scalar};

/// Report high-voltage copper outside the outline inset by `edge_clearance`.
/// Empty selection includes every layer. Missing outline skips review. For
/// rectangular outlines a certified interior box skips subtraction. Otherwise
/// report only components strictly above `min_area`, with a finite marker.
/// Failed inset or shared denial blocks the review. A failed subtraction or
/// report affects its own feature. This measures planar intrusion, not creepage.
pub fn high_voltage_edge_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    edge_clearance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    const CHECK: &str = "high-voltage-edge-readiness";
    review_board(board, CHECK, |findings| {
        let Some(outline) = &board.board_outline else {
            return Ok(());
        };
        let rect = axis_aligned_outline_rect(outline);
        let margin = native_radius_upper(edge_clearance);
        let Some(allowed) = record_result(
            findings,
            offset_for_check(
                outline,
                -edge_clearance.clone(),
                CHECK,
                vec!["KiCad Edge.Cuts".into()],
            ),
        ) else {
            return Ok(());
        };
        let mut differences = 0;
        for feature in selected_copper_features(board, selected_layers) {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            let Some(net) = feature
                .net
                .as_deref()
                .filter(|net| looks_high_voltage_net(net))
            else {
                continue;
            };
            if rect
                .as_ref()
                .is_some_and(|rect| feature_bounds_inside_rect_margin(feature, rect, margin))
            {
                continue;
            }
            differences += 1;
            let layers = vec![feature.layer.clone(), "KiCad Edge.Cuts".into()];
            let Some(intrusion) = record_result(
                findings,
                difference_for_check(&feature.region, &allowed, CHECK, layers.clone()),
            ) else {
                continue;
            };
            review_finding(board, CHECK, findings, || {
                let shapes =
                    multipolygon_to_shapes_scalar(&intrusion.try_to_multipolygon()?, min_area)?;
                if shapes.is_empty() {
                    return Ok(None);
                }
                Ok(Some(Violation::new(
                    CHECK,
                    Severity::Warning,
                    layers,
                    None,
                    shapes,
                    vec![feature.try_location_f64()?],
                    Some(format!(
                        "likely high-voltage net {net} is within {:.6} of the board edge; review edge creepage, clearance, and routed-slot barrier intent",
                        edge_clearance
                    )),
                )))
            });
        }
        log::trace!(
            "{CHECK}: source={} differences={differences} edge_clearance={:#.6} violations={}",
            board.source,
            edge_clearance.diagnostic_decimal(-256),
            findings.len()
        );
        Ok(())
    })
}

/// High-voltage copper against other nets, once per high-voltage pair.
/// Empty selection includes every layer. Name hints select same-layer pairs
/// with unequal net labels. Expand the source by `clearance` and report overlap
/// components strictly above `min_area`. If none survive, a boundary gap at
/// most `clearance` requires two finite markers. Failed geometry blocks only
/// dependent findings unless the shared budget is exhausted.
pub fn voltage_clearance_readiness(
    board: &BoardModel,
    clearance: &Scalar,
    selected_layers: &[String],
    min_area: &Scalar,
) -> Vec<Violation> {
    PairRule::Voltage.review(board, selected_layers, clearance, min_area)
}

/// High-voltage copper against protective earth, shield or chassis nets.
/// Empty selection includes every layer. Name hints select same-layer pairs
/// with unequal net labels. Expand the source by `clearance` and report overlap
/// components strictly above `min_area`. If none survive, a boundary gap at
/// most `clearance` requires two finite markers. Failed geometry blocks only
/// dependent findings unless the shared budget is exhausted.
pub fn protective_earth_spacing_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    clearance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    PairRule::Earth.review(board, selected_layers, clearance, min_area)
}

/// Surge and fuse copper against unrelated nets outside the protection group.
/// The protection group includes high voltage, ground, earth and surge names.
/// Empty selection includes every layer. Name hints select same-layer pairs
/// with unequal net labels. Expand the source by `keepout` and report overlap
/// components strictly above `min_area`. If none survive, a boundary gap at
/// most `keepout` requires two finite markers. Failed geometry blocks only
/// dependent findings unless the shared budget is exhausted.
pub fn surge_protection_keepout_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    keepout: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    PairRule::Surge.review(board, selected_layers, keepout, min_area)
}

/// Select connector, fast signal and RF names without a clamp hint whose
/// copper boundary lies within `edge_distance` of the outline boundary.
/// Missing outline or empty boundaries supply no edge candidates. Empty layer
/// selection includes all. A different ESD, chassis or ground feature on the
/// same layer qualifies by authored center within the closed search radius.
/// A refused comparison blocks a claim of absence unless another center
/// qualifies. Failed markers remain local unless shared work is denied.
pub fn esd_protection_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    edge_distance: &Scalar,
    protection_search_radius: &Scalar,
) -> Vec<Violation> {
    esd_review(
        board,
        selected_layers,
        Some(edge_distance),
        protection_search_radius,
    )
}

/// Review clamp-like names for a distinct same-layer ground or chassis anchor
/// within the closed radius. Empty selection includes every layer. This
/// placement proxy does not establish a connected, low-inductance path.
/// Unresolved candidates require a proved alternative or a blocking finding.
/// A failed marker affects one source unless shared work is denied.
pub fn esd_return_path_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    return_search_radius: &Scalar,
) -> Vec<Violation> {
    esd_review(board, selected_layers, None, return_search_radius)
}

/// With an edge threshold, review exposed inputs for protection. Otherwise
/// review the protectors themselves for returns. Index the tested anchors
/// independently of the copper outlines and exclude the source by identity.
fn esd_review(
    board: &BoardModel,
    layers: &[String],
    edge: Option<&Scalar>,
    radius: &Scalar,
) -> Vec<Violation> {
    let check = if edge.is_some() {
        "esd-protection-readiness"
    } else {
        "esd-return-path-readiness"
    };
    review_board(board, check, |findings| {
        if edge.is_some() && board.board_outline.is_none() {
            return Ok(());
        }
        let features = selected_copper_features(board, layers);
        let targets = features
            .iter()
            .copied()
            .filter(|f| {
                f.net.as_deref().is_some_and(|net| {
                    looks_chassis_net(net)
                        || looks_ground_net(net)
                        || (edge.is_some() && looks_esd_protection_net(net))
                })
            })
            .collect::<Vec<_>>();
        let index = NativePointSpatialIndex::new(targets.iter().map(|f| &f.location), radius);
        let mut comparisons = 0;
        let mut candidates = 0;
        for feature in features {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            let Some(net) = feature.net.as_deref() else {
                continue;
            };
            let clamp = looks_esd_protection_net(net);
            if edge.is_some() && (clamp || !looks_connector_edge_rate_net(net))
                || edge.is_none() && !clamp
            {
                continue;
            }
            review_finding(board, check, findings, || {
                let gap = if let Some((limit, outline)) = edge.zip(board.board_outline.as_ref()) {
                    let Some(gap) = region_boundary_distance(&feature.region, outline)? else {
                        return Ok(None);
                    };
                    if crate::scalar::try_compare(&gap, limit)?.is_gt() {
                        return Ok(None);
                    }
                    Some(gap)
                } else {
                    None
                };
                let nearby = index.candidates_near(&feature.location);
                candidates += nearby.len();
                let found = any_match(nearby, |i| {
                    let target = targets[i];
                    if target.layer != feature.layer || std::ptr::eq(feature, target) {
                        return Ok(false);
                    }
                    comparisons += 1;
                    points_within_radius(&feature.location, &target.location, radius)
                })?;
                if found {
                    return Ok(None);
                }
                let radius = radius.diagnostic_decimal(-256);
                let message = if let Some(gap) = gap {
                    format!(
                        "likely edge connector net {net:?} is {:#.6} from board edge without parsed ESD/chassis/ground protection copper within {radius:#.6}",
                        gap.diagnostic_decimal(-256)
                    )
                } else {
                    format!(
                        "likely ESD protection net {net:?} has no parsed same-layer ground or chassis return copper within {radius:#.6}; review TVS clamp loop inductance and discharge path"
                    )
                };
                Ok(Some(Violation::new(
                    check,
                    Severity::Warning,
                    vec![feature.layer.clone()],
                    None,
                    Vec::new(),
                    vec![feature.try_location_f64()?],
                    Some(message),
                )))
            });
        }
        log::trace!(
            "{check}: source={} targets={} buckets={} radius={:#.6} candidates={candidates} comparisons={comparisons} violations={}",
            board.source,
            targets.len(),
            index.bucket_count(),
            radius.diagnostic_decimal(-256),
            findings.len()
        );
        Ok(())
    })
}

/// Include safety-ground, earth, chassis, shield and PE suffix conventions.
pub(super) fn looks_protective_earth_net(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    matches!(
        normalized.as_str(),
        "PE" | "EARTH" | "PROTECTIVE_EARTH" | "PROTECTIVE-EARTH" | "SAFETY_GND"
    ) || normalized.contains("CHASSIS")
        || normalized.contains("SHIELD")
        || normalized.ends_with("_PE")
        || normalized.ends_with("-PE")
        || normalized.contains("EARTH")
}

/// Match clamp and transient protection substrings without inferring a device type.
fn looks_esd_protection_net(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    let tokens = [
        "ESD",
        "TVS",
        "CLAMP",
        "PROTECT",
        "PROTECTION",
        "SURGE",
        "SPARK",
        "TRANSIENT",
    ];

    tokens.iter().any(|token| normalized.contains(token))
}

/// Match arrester, fuse and transient suppression hints after ASCII case folding.
pub(super) fn looks_surge_protection_net(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    let tokens = [
        "MOV", "VARISTOR", "GDT", "SPARK", "SPARKGAP", "SURGE", "FUSE", "FUSED", "TVS", "PTC",
    ];

    tokens.iter().any(|token| normalized.contains(token))
}

/// Exempt likely supply, return, earth and protection conductors from surge review.
pub(super) fn allowed_surge_neighbor_net(net: &str) -> bool {
    looks_high_voltage_net(net)
        || looks_ground_net(net)
        || looks_protective_earth_net(net)
        || looks_surge_protection_net(net)
}

/// Check name selection, geometry and layer isolation on parsed-style boards.
#[cfg(test)]
mod tests {
    use std::time::Instant;

    use crate::LayerMetadata;
    use crate::checks::copper_fixtures::{board_with_copper, copper_disc, copper_disc_on_layer};
    use crate::geometry::{polygons_to_profile, rect_polygon};
    use crate::kicad::{BoardModel, CopperFeature, CopperKind};

    use super::{
        esd_protection_readiness, esd_return_path_readiness, high_voltage_edge_readiness,
        protective_earth_spacing_readiness, surge_protection_keepout_readiness,
        voltage_clearance_readiness,
    };

    #[test]
    /// Warn when a clamp has no local discharge return.
    fn esd_return_path_readiness_reports_clamp_without_ground_or_chassis() {
        let board = board_with_copper(vec![copper_disc(
            "USB_ESD_CLAMP",
            CopperKind::Pad,
            [0.0, 0.0],
            0.20,
        )]);

        let violations = esd_return_path_readiness(&board, &[], &crate::scalar::scalar("0.50"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "esd-return-path-readiness");
    }

    #[test]
    /// Accept a nearby chassis anchor and skip an unselected clamp.
    fn esd_return_path_readiness_accepts_nearby_return_or_selected_out_layer() {
        let board = board_with_copper(vec![
            copper_disc_on_layer("USB_ESD_CLAMP", CopperKind::Pad, "B.Cu", [0.0, 0.0], 0.20),
            copper_disc_on_layer("CHASSIS", CopperKind::Pad, "B.Cu", [0.25, 0.0], 0.20),
        ]);

        assert!(esd_return_path_readiness(&board, &[], &crate::scalar::scalar("0.50")).is_empty());
        assert!(
            esd_return_path_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.50")
            )
            .is_empty()
        );
    }

    #[test]
    /// Require the voltage warning for adjacent HV and ground copper.
    fn voltage_clearance_readiness_reports_likely_high_voltage_proximity() {
        let board = board_with_copper(vec![
            copper_rect("HV_BUS", CopperKind::Segment, "F.Cu", 0.0, 0.0, 1.0, 0.2),
            copper_rect("GND", CopperKind::Segment, "F.Cu", 1.1, 0.0, 2.0, 0.2),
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

    #[test]
    /// Retain only the near same-layer ground among a large field.
    fn voltage_clearance_readiness_culls_sparse_copper_fields() {
        let mut copper = sparse_rects("GPIO", 2_000, 100.0);
        copper.push(copper_rect(
            "HV_BUS",
            CopperKind::Segment,
            "F.Cu",
            0.0,
            0.0,
            1.0,
            0.2,
        ));
        copper.push(copper_rect(
            "GND_NEAR",
            CopperKind::Segment,
            "F.Cu",
            1.1,
            0.0,
            2.0,
            0.2,
        ));
        copper.push(copper_rect(
            "GND_OTHER_LAYER",
            CopperKind::Segment,
            "B.Cu",
            1.1,
            0.0,
            2.0,
            0.2,
        ));
        let board = board_with_copper(copper);

        let violations = voltage_clearance_readiness(
            &board,
            &crate::scalar::scalar("0.30"),
            &[],
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert!(violations[0].message.as_ref().is_some_and(|message| {
            message.contains("GND_NEAR") && !message.contains("GND_OTHER_LAYER")
        }));
    }

    #[test]
    /// Flag a protective-earth neighbor inside the HV clearance.
    fn protective_earth_spacing_readiness_reports_hv_near_chassis() {
        let board = board_with_copper(vec![
            copper_rect("HV_BUS", CopperKind::Segment, "F.Cu", 0.0, 0.0, 1.0, 0.2),
            copper_rect("PE", CopperKind::Segment, "F.Cu", 1.2, 0.0, 2.0, 0.2),
        ]);

        let violations = protective_earth_spacing_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.30"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "protective-earth-spacing-readiness");
    }

    #[test]
    /// Exclude distant earth and nearby ordinary signal copper.
    fn protective_earth_spacing_readiness_allows_distant_or_non_protective_copper() {
        let distant = board_with_copper(vec![
            copper_rect("HV_BUS", CopperKind::Segment, "F.Cu", 0.0, 0.0, 1.0, 0.2),
            copper_rect("PE", CopperKind::Segment, "F.Cu", 2.0, 0.0, 3.0, 0.2),
        ]);
        let ordinary = board_with_copper(vec![
            copper_rect("HV_BUS", CopperKind::Segment, "F.Cu", 0.0, 0.0, 1.0, 0.2),
            copper_rect("GPIO", CopperKind::Segment, "F.Cu", 1.2, 0.0, 2.0, 0.2),
        ]);

        assert!(
            protective_earth_spacing_readiness(
                &distant,
                &[],
                &crate::scalar::scalar("0.30"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
        assert!(
            protective_earth_spacing_readiness(
                &ordinary,
                &[],
                &crate::scalar::scalar("0.30"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
    }

    #[test]
    /// Review the back-side chassis pair only when that layer is selected.
    fn protective_earth_spacing_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![
            copper_rect("HV_BUS", CopperKind::Segment, "B.Cu", 0.0, 0.0, 1.0, 0.2),
            copper_rect("CHASSIS", CopperKind::Segment, "B.Cu", 1.2, 0.0, 2.0, 0.2),
        ]);

        assert!(
            protective_earth_spacing_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.30"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
        assert_eq!(
            protective_earth_spacing_readiness(
                &board,
                &["B.Cu".to_string()],
                &crate::scalar::scalar("0.30"),
                &crate::scalar::scalar("1.0e-9")
            )
            .len(),
            1
        );
    }

    #[test]
    /// Reject a distant chassis field without a spacing warning.
    fn protective_earth_spacing_readiness_culls_sparse_large_cases() {
        let mut copper = vec![copper_rect(
            "HV_BUS",
            CopperKind::Segment,
            "F.Cu",
            0.0,
            0.0,
            1.0,
            0.2,
        )];
        for index in 0..500 {
            let x = 100.0 + index as f64 * 2.0;
            copper.push(copper_rect(
                "CHASSIS",
                CopperKind::Segment,
                "F.Cu",
                x,
                0.0,
                x + 1.0,
                0.2,
            ));
        }
        let board = board_with_copper(copper);

        let violations = protective_earth_spacing_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.30"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert!(violations.is_empty());
    }

    #[test]
    /// Flag unrelated GPIO in the MOV keepout.
    fn surge_protection_keepout_readiness_reports_unrelated_copper() {
        let board = board_with_copper(vec![
            copper_rect("MOV_LINE", CopperKind::Pad, "F.Cu", 0.0, 0.0, 0.5, 0.5),
            copper_rect("GPIO", CopperKind::Segment, "F.Cu", 0.7, 0.0, 1.2, 0.5),
        ]);

        let violations = surge_protection_keepout_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.30"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "surge-protection-keepout-readiness");
    }

    #[test]
    /// Permit supply, earth and ground connections around the protector.
    fn surge_protection_keepout_readiness_allows_expected_surge_neighbors() {
        let board = board_with_copper(vec![
            copper_rect("MOV_LINE", CopperKind::Pad, "F.Cu", 0.0, 0.0, 0.5, 0.5),
            copper_rect("HV_BUS", CopperKind::Segment, "F.Cu", 0.7, 0.0, 1.2, 0.5),
            copper_rect("PE", CopperKind::Segment, "F.Cu", -0.7, 0.0, -0.2, 0.5),
            copper_rect("GND", CopperKind::Segment, "F.Cu", 0.0, 0.7, 0.5, 1.2),
        ]);

        let violations = surge_protection_keepout_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.30"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert!(violations.is_empty());
    }

    #[test]
    /// Require selection of the fuse layer before reporting its neighbor.
    fn surge_protection_keepout_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![
            copper_rect("FUSE_IN", CopperKind::Pad, "B.Cu", 0.0, 0.0, 0.5, 0.5),
            copper_rect("GPIO", CopperKind::Segment, "B.Cu", 0.7, 0.0, 1.2, 0.5),
        ]);

        assert!(
            surge_protection_keepout_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.30"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
        assert_eq!(
            surge_protection_keepout_readiness(
                &board,
                &["B.Cu".to_string()],
                &crate::scalar::scalar("0.30"),
                &crate::scalar::scalar("1.0e-9")
            )
            .len(),
            1
        );
    }

    #[test]
    /// Keep remote neighbors out of surge review.
    fn surge_protection_keepout_readiness_culls_sparse_large_cases() {
        let mut copper = vec![copper_rect(
            "MOV_LINE",
            CopperKind::Pad,
            "F.Cu",
            0.0,
            0.0,
            0.5,
            0.5,
        )];
        for index in 0..500 {
            let x = 100.0 + index as f64 * 2.0;
            copper.push(copper_rect(
                "GPIO",
                CopperKind::Segment,
                "F.Cu",
                x,
                0.0,
                x + 0.5,
                0.5,
            ));
        }
        let board = board_with_copper(copper);

        let violations = surge_protection_keepout_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.30"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert!(violations.is_empty());
    }

    #[test]
    /// Report high-voltage intrusion into the board-edge band.
    fn high_voltage_edge_readiness_reports_hv_copper_near_outline() {
        let mut board = board_with_outline(square(0.0, 0.0, 10.0, 10.0));
        board.copper = vec![copper_rect(
            "HV_BUS",
            CopperKind::Segment,
            "F.Cu",
            0.2,
            4.0,
            1.0,
            4.4,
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

    #[test]
    /// Require one edge finding within the time bound despite many interior boxes.
    fn high_voltage_edge_readiness_culls_rectangular_interior_copper_fields() {
        let mut board = board_with_outline(square(0.0, 0.0, 100.0, 100.0));
        board.copper = (0..2_000)
            .map(|index| {
                let x = 5.0 + (index % 50) as f64 * 1.5;
                let y = 5.0 + (index / 50) as f64 * 1.5;
                copper_rect(
                    &format!("HV_BUS_{index}"),
                    CopperKind::Segment,
                    "F.Cu",
                    x,
                    y,
                    x + 0.5,
                    y + 0.2,
                )
            })
            .collect();
        board.copper.push(copper_rect(
            "MAINS_L",
            CopperKind::Segment,
            "F.Cu",
            0.20,
            50.0,
            1.0,
            50.2,
        ));

        let started = Instant::now();
        let violations = high_voltage_edge_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.80"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed().as_secs_f64() < 2.0,
            "high-voltage edge review should skip rectangular interior copper before exact difference"
        );
    }

    #[test]
    /// Require a protection warning for an exposed unprotected interface.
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
    }

    #[test]
    /// Accept one local TVS among distant protective pads.
    fn esd_protection_readiness_culls_sparse_protection_fields() {
        let mut board = board_with_outline(square(0.0, 0.0, 20.0, 20.0));
        board.copper = sparse_rects("USB_TVS", 2_000, 100.0);
        board.copper.push(copper_rect(
            "USB_D_P",
            CopperKind::Pad,
            "F.Cu",
            0.4,
            8.0,
            1.0,
            8.6,
        ));
        board.copper.push(copper_rect(
            "USB_TVS_NEAR",
            CopperKind::Pad,
            "F.Cu",
            1.4,
            8.0,
            2.0,
            8.6,
        ));

        assert!(
            esd_protection_readiness(
                &board,
                &[],
                &crate::scalar::scalar("1.0"),
                &crate::scalar::scalar("2.0")
            )
            .is_empty()
        );
    }

    #[test]
    /// Accept a local chassis anchor despite remote labeled copper.
    fn esd_return_path_readiness_culls_sparse_return_fields() {
        let mut copper = sparse_rects("GND", 2_000, 100.0);
        copper.push(copper_disc(
            "USB_ESD_CLAMP",
            CopperKind::Pad,
            [0.0, 0.0],
            0.20,
        ));
        copper.push(copper_disc("CHASSIS", CopperKind::Pad, [0.25, 0.0], 0.20));
        let board = board_with_copper(copper);

        assert!(esd_return_path_readiness(&board, &[], &crate::scalar::scalar("0.50")).is_empty());
    }

    /// Attach a named polygonal outline to an otherwise empty board.
    fn board_with_outline(outline: crate::geometry::Polygon<f64>) -> BoardModel {
        BoardModel {
            source: "test".to_string(),
            copper: Vec::new(),
            drills: Vec::new(),
            board_outline: Some(polygons_to_profile(
                vec![outline],
                Some(LayerMetadata {
                    name: "outline".to_string(),
                }),
            )),
            panel_features: None,
        }
    }

    /// Construct an axis-aligned rectangle from opposite corners.
    fn square(min_x: f64, min_y: f64, max_x: f64, max_y: f64) -> crate::geometry::Polygon<f64> {
        rect_polygon(
            [(min_x + max_x) / 2.0, (min_y + max_y) / 2.0],
            [max_x - min_x, max_y - min_y],
            0.0,
        )
    }

    /// Place rectangular copper and its midpoint on a specified layer.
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

    /// Distribute labeled front segments on a three-unit grid.
    fn sparse_rects(prefix: &str, count: usize, offset_x: f64) -> Vec<CopperFeature> {
        (0..count)
            .map(|index| {
                let x = offset_x + (index % 100) as f64 * 3.0;
                let y = (index / 100) as f64 * 3.0;
                copper_rect(
                    &format!("{prefix}{index}"),
                    CopperKind::Segment,
                    "F.Cu",
                    x,
                    y,
                    x + 1.0,
                    y + 0.2,
                )
            })
            .collect()
    }
}
