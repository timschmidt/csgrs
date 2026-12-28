//! Return-path continuity checks for high-speed copper.
//!
//! These checks use parsed copper geometry plus net-name intent to find review
//! targets that ordinary same-net connectivity checks do not see.
//!
//! Reliability note: split-plane findings infer the reference conductor from
//! same-layer ground zones and high-speed net names. That makes them useful for
//! default readiness sweeps, but suspect for waiver-quality decisions until the
//! stackup, adjacent reference layer, and source CAD constraints are reviewed.

use super::board::{looks_high_speed_net, selected_copper_features};
use super::copper_pairs::NearbyCopper;
use super::distance::region_boundaries_within;
use super::measurements::any_match;
use super::{
    combine_regions, difference_for_check, geometry_result_for_check, record_result, review_board,
    review_finding,
};
use crate::geometry::multipolygon_to_shapes_scalar;
use crate::kicad::{BoardModel, CopperFeature, CopperKind};
use crate::report::{Severity, Violation};
use crate::{PcbGeometryUncertainty, PcbRegionExt, Scalar};

/// Review fast segments against same-layer ground zones. Empty layer selection
/// includes all. Select zones with a boundary gap at most `search_distance`.
/// Require two selected boundaries farther apart than that limit, subtract the
/// native union of all selected zones, and mark uncovered components strictly
/// above `min_area`. This proxy cannot establish disconnected ground islands.
/// An incomplete zone selection, failed operation or missing report blocks
/// the segment. Shared work denial invalidates the entire review.
pub fn split_plane_crossing_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    search_distance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    /// Identify uncovered fast traces near separated ground zone boundaries,
    /// including failures to select or subtract those zones.
    const CHECK: &str = "split-plane-crossing-readiness";
    review_board(board, CHECK, |findings| {
        let features = selected_copper_features(board, selected_layers);
        let zones = NearbyCopper::new(&features, search_distance, |f| {
            f.kind == CopperKind::Zone && f.net.as_deref().is_some_and(looks_ground_net)
        })?;
        let mut segments = 0;
        for feature in features {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            if feature.kind != CopperKind::Segment {
                continue;
            }
            let Some(net) = feature
                .net
                .as_deref()
                .filter(|net| looks_high_speed_net(net))
            else {
                continue;
            };
            segments += 1;
            let Some(Some((ground, count))) = geometry_result_for_check(
                split_ground(&zones, feature, search_distance),
                CHECK,
                &[&feature.layer],
                findings,
            ) else {
                continue;
            };
            let layers = vec![feature.layer.clone(), "nearby KiCad ground zones".into()];
            let Some(uncovered) = record_result(
                findings,
                difference_for_check(&feature.region, &ground, CHECK, layers.clone()),
            ) else {
                continue;
            };
            review_finding(board, CHECK, findings, || {
                let shapes =
                    multipolygon_to_shapes_scalar(&uncovered.try_to_multipolygon()?, min_area)?;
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
                        "likely high-speed net {net} has uncovered copper near {count} same-layer ground zones with a separated boundary pair; review reference-plane continuity, stitching, or route placement"
                    )),
                )))
            });
        }
        log::trace!(
            "{CHECK}: source={} segments={segments} search_distance={:#.6} violations={}",
            board.source,
            search_distance.diagnostic_decimal(-256),
            findings.len()
        );
        Ok(())
    })
}

/// All nearby zones contribute to coverage, so an unknown membership blocks
/// subtraction. In contrast, any one certified separated pair is sufficient.
fn split_ground(
    zones: &NearbyCopper<'_>,
    feature: &CopperFeature,
    radius: &Scalar,
) -> Result<Option<(crate::PcbRegion, usize)>, PcbGeometryUncertainty> {
    let mut nearby = Vec::new();
    for (_, zone) in zones.near(feature)? {
        if region_boundaries_within(&feature.region, &zone.region, radius)? {
            nearby.push(&zone.region);
        }
    }
    let pairs = nearby
        .iter()
        .enumerate()
        .flat_map(|(i, &left)| nearby[i + 1..].iter().map(move |&right| (left, right)));
    if !any_match(pairs, |(left, right)| {
        region_boundaries_within(left, right, radius).map(|close| !close)
    })? {
        return Ok(None);
    }
    let count = nearby.len();
    Ok(Some((
        combine_regions(nearby.into_iter().cloned().collect())?,
        count,
    )))
}

/// Warn on fast non-via, non-ground features without a same-layer return
/// boundary at or within `maximum_return_distance`. Empty selection includes
/// every layer. Ground includes shield and chassis hints. Boundary proximity
/// ignores containment alone and makes no connectivity or impedance claim.
/// A proved match settles the query. Otherwise failed comparisons or marker
/// projections block that feature, subject to shared exhaustion.
pub fn return_path_proximity_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    maximum_return_distance: &Scalar,
) -> Vec<Violation> {
    /// Attribute missing ground boundaries and failed proximity queries to the
    /// review of fast copper features other than vias.
    const CHECK: &str = "return-path-proximity-readiness";
    review_board(board, CHECK, |findings| {
        let features = selected_copper_features(board, selected_layers);
        let grounds = NearbyCopper::new(&features, maximum_return_distance, |f| {
            f.net.as_deref().is_some_and(looks_ground_net)
        })?;
        let mut pairs = 0;
        for feature in features {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            if feature.kind == CopperKind::Via {
                continue;
            }
            let Some(net) = feature
                .net
                .as_deref()
                .filter(|net| !looks_ground_net(net) && looks_high_speed_net(net))
            else {
                continue;
            };
            review_finding(board, CHECK, findings, || {
                if any_match(grounds.near(feature)?, |(_, ground)| {
                    pairs += 1;
                    region_boundaries_within(
                        &feature.region,
                        &ground.region,
                        maximum_return_distance,
                    )
                })? {
                    return Ok(None);
                }
                Ok(Some(Violation::new(
                    CHECK,
                    Severity::Warning,
                    vec![feature.layer.clone()],
                    None,
                    Vec::new(),
                    vec![feature.try_location_f64()?],
                    Some(format!(
                        "likely high-speed net {net} has {:?} copper without a same-layer ground boundary within review distance {:.6}",
                        feature.kind, maximum_return_distance
                    )),
                )))
            });
        }
        log::trace!(
            "{CHECK}: source={} exact_pairs={pairs} max_distance={:#.6} violations={}",
            board.source,
            maximum_return_distance.diagnostic_decimal(-256),
            findings.len()
        );
        Ok(())
    })
}

/// Use GND prefixes and analog, digital, power, shield or chassis substrings.
fn looks_ground_net(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    normalized == "GND"
        || normalized == "GROUND"
        || normalized.starts_with("GND_")
        || normalized.starts_with("GND-")
        || normalized.contains("AGND")
        || normalized.contains("DGND")
        || normalized.contains("PGND")
        || normalized.contains("SHIELD")
        || normalized.contains("CHASSIS")
}

/// Check name selection, geometry and layer isolation on parsed-style boards.
#[cfg(test)]
mod tests {
    use std::time::Instant;

    use super::*;
    use crate::geometry::{line_polygon, rect_polygon};
    use crate::{LayerMetadata, geometry::polygons_to_profile};

    /// Keep supplied feature order with no outline or drill data.
    fn board(copper: Vec<CopperFeature>) -> BoardModel {
        BoardModel {
            source: "unit".to_string(),
            copper,
            drills: Vec::new(),
            board_outline: None,
            panel_features: None,
        }
    }

    /// Place a front segment at its endpoint midpoint with the supplied width.
    fn segment(net: &str, start: [f64; 2], end: [f64; 2], width: f64) -> CopperFeature {
        CopperFeature {
            layer: "F.Cu".to_string(),
            net: Some(net.to_string()),
            kind: CopperKind::Segment,
            location: [
                crate::geometry::exact_real((start[0] + end[0]) / 2.0),
                crate::geometry::exact_real((start[1] + end[1]) / 2.0),
            ],
            region: polygons_to_profile(
                vec![line_polygon(start, end, width).expect("test segment should be valid")],
                Some(LayerMetadata {
                    name: "test segment".to_string(),
                }),
            ),
        }
    }

    /// Center a rectangular front ground candidate on its authored anchor.
    fn zone(net: &str, center: [f64; 2], size: [f64; 2]) -> CopperFeature {
        CopperFeature {
            layer: "F.Cu".to_string(),
            net: Some(net.to_string()),
            kind: CopperKind::Zone,
            location: [
                crate::geometry::exact_real(center[0]),
                crate::geometry::exact_real(center[1]),
            ],
            region: polygons_to_profile(
                vec![rect_polygon(center, size, 0.0)],
                Some(LayerMetadata {
                    name: "test zone".to_string(),
                }),
            ),
        }
    }

    #[test]
    /// Require uncovered report geometry across a gap under the fast trace.
    fn split_plane_crossing_reports_high_speed_segment_across_gap() {
        let board = board(vec![
            zone("GND", [-1.25, 0.0], [1.5, 1.0]),
            zone("GND", [1.25, 0.0], [1.5, 1.0]),
            segment("USB_DP", [-2.0, 0.0], [2.0, 0.0], 0.10),
        ]);

        let violations = split_plane_crossing_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.05"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check(), "split-plane-crossing-readiness");
        assert!(!violations[0].polygons().is_empty());
    }

    #[test]
    /// Reject a split claim over a single continuous zone.
    fn split_plane_crossing_allows_continuous_ground_zone() {
        let board = board(vec![
            zone("GND", [0.0, 0.0], [4.5, 1.0]),
            segment("USB_DP", [-2.0, 0.0], [2.0, 0.0], 0.10),
        ]);

        let violations = split_plane_crossing_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.05"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert!(violations.is_empty());
    }

    #[test]
    /// Ignore the same ground gap under a low-speed segment.
    fn split_plane_crossing_ignores_low_speed_segment() {
        let board = board(vec![
            zone("GND", [-1.25, 0.0], [1.5, 1.0]),
            zone("GND", [1.25, 0.0], [1.5, 1.0]),
            segment("GPIO_LED", [-2.0, 0.0], [2.0, 0.0], 0.10),
        ]);

        let violations = split_plane_crossing_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.05"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert!(violations.is_empty());
    }

    #[test]
    /// Exclude the front trace when reviewing only the opposite layer.
    fn split_plane_crossing_respects_selected_layers() {
        let board = board(vec![
            zone("GND", [-1.25, 0.0], [1.5, 1.0]),
            zone("GND", [1.25, 0.0], [1.5, 1.0]),
            segment("USB_DP", [-2.0, 0.0], [2.0, 0.0], 0.10),
        ]);

        let violations = split_plane_crossing_readiness(
            &board,
            &[String::from("B.Cu")],
            &crate::scalar::scalar("0.05"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert!(violations.is_empty());
    }

    #[test]
    /// Reject remote zones within the sparse fixture time bound.
    fn split_plane_crossing_culls_sparse_large_cases() {
        let mut copper = vec![segment("USB_DP", [-2.0, 0.0], [2.0, 0.0], 0.10)];
        for index in 0..2_000 {
            copper.push(zone(
                "GND",
                [
                    100.0 + (index % 100) as f64 * 3.0,
                    100.0 + (index / 100) as f64 * 3.0,
                ],
                [1.0, 1.0],
            ));
        }
        let board = board(copper);

        let started = Instant::now();
        let violations = split_plane_crossing_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.05"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert!(violations.is_empty());
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "split-plane crossing should index sparse ground zones before exact distance review"
        );
    }

    #[test]
    /// Warn on fast copper without local return evidence.
    fn return_path_proximity_reports_high_speed_segment_without_ground() {
        let board = board(vec![
            segment("USB_DP", [0.0, 0.0], [1.0, 0.0], 0.10),
            segment("GND", [4.0, 0.0], [5.0, 0.0], 0.10),
        ]);

        let violations =
            return_path_proximity_readiness(&board, &[], &crate::scalar::scalar("0.50"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check(), "return-path-proximity-readiness");
    }

    #[test]
    /// Accept ground inside the boundary review distance.
    fn return_path_proximity_allows_nearby_ground() {
        let board = board(vec![
            segment("USB_DP", [0.0, 0.0], [1.0, 0.0], 0.10),
            segment("GND", [0.0, 0.30], [1.0, 0.30], 0.10),
        ]);

        let violations =
            return_path_proximity_readiness(&board, &[], &crate::scalar::scalar("0.50"));

        assert!(violations.is_empty());
    }

    #[test]
    /// Exclude vias, reference conductors and slow signals as sources.
    fn return_path_proximity_ignores_vias_ground_and_low_speed_nets() {
        let board = board(vec![
            segment("GPIO_LED", [0.0, 0.0], [1.0, 0.0], 0.10),
            segment("GND", [3.0, 0.0], [4.0, 0.0], 0.10),
            CopperFeature {
                layer: "F.Cu".to_string(),
                net: Some("USB_DP".to_string()),
                kind: CopperKind::Via,
                location: [crate::scalar::scalar("8"), crate::Scalar::zero()],
                region: polygons_to_profile(
                    vec![rect_polygon([8.0, 0.0], [0.20, 0.20], 0.0)],
                    Some(LayerMetadata {
                        name: "test via".to_string(),
                    }),
                ),
            },
        ]);

        let violations =
            return_path_proximity_readiness(&board, &[], &crate::scalar::scalar("0.50"));

        assert!(violations.is_empty());
    }

    #[test]
    /// Skip a fast segment on an unselected layer.
    fn return_path_proximity_respects_selected_layers() {
        let board = board(vec![segment("USB_DP", [0.0, 0.0], [1.0, 0.0], 0.10)]);

        let violations = return_path_proximity_readiness(
            &board,
            &[String::from("B.Cu")],
            &crate::scalar::scalar("0.50"),
        );

        assert!(violations.is_empty());
    }

    #[test]
    /// Keep the missing-return warning within the sparse fixture time bound.
    fn return_path_proximity_culls_sparse_large_cases() {
        let mut copper = vec![segment("USB_DP", [0.0, 0.0], [1.0, 0.0], 0.10)];
        for index in 0..2_000 {
            copper.push(segment(
                "GND",
                [100.0 + index as f64 * 3.0, 100.0],
                [101.0 + index as f64 * 3.0, 100.0],
                0.10,
            ));
        }
        let board = board(copper);
        let start = Instant::now();

        let violations =
            return_path_proximity_readiness(&board, &[], &crate::scalar::scalar("0.50"));

        assert_eq!(violations.len(), 1);
        assert!(
            start.elapsed().as_secs_f64() < 2.0,
            "return-path proximity should index sparse same-layer ground fields"
        );
    }
}
