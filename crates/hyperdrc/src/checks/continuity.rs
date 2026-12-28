//! Same-net continuity readiness checks.
//!
//! These checks look for geometry patterns that can break an otherwise routed
//! net before bare-board electrical test. They intentionally stay separate from
//! generic drill clearance because the review question is continuity, not just
//! manufacturing spacing.
//!
//! Reliability note: this module uses parsed copper/drill geometry as a proxy
//! for true net connectivity. Verify any release-blocking result against KiCad
//! DRC, generated CAM data, and electrical test outputs.

use super::board::selected_copper_features;
use super::drill::keepout::DiskReview;
use super::spatial::NativeRegionSpatialIndex;
use super::{intersection_for_check, record_result, review_board, review_finding};
use crate::geometry::multipolygon_to_shapes_scalar;
use crate::kicad::{BoardModel, CopperKind, DrillFeature};
use crate::report::{Severity, Violation};
use crate::{PcbRegionExt, Scalar};
use std::collections::BTreeMap;

/// Report a nonempty regularized intersection between distinct named nets
/// once per pair on each selected layer. Empty selection includes every layer.
/// Native enclosures order and prune candidates. A missing enclosure keeps
/// the pair eligible. Tangency alone has no area. `min_area` filters displayed
/// components strictly, leaving the error and both required anchors intact.
/// Failed intersections or projections affect only that pair unless shared
/// work is denied. This tests geometric isolation without inferring net intent.
pub fn different_net_short_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    min_area: &Scalar,
) -> Vec<Violation> {
    /// Tie distinct-net overlap errors and uncertain intersections to the same
    /// isolation check, even when no display shape survives the area filter.
    const CHECK: &str = "different-net-short-readiness";
    review_board(board, CHECK, |findings| {
        let mut layers = BTreeMap::new();
        for feature in selected_copper_features(board, selected_layers) {
            if feature.net.is_some() {
                layers
                    .entry(feature.layer.as_str())
                    .or_insert_with(Vec::new)
                    .push(feature);
            }
        }
        let zero = Scalar::zero();
        let mut pairs = 0;
        for (layer, features) in layers {
            if features.len() < 2 {
                continue;
            }
            // Keep the lower-left sweep order for ordinary boxes. Missing
            // boxes sort last in source order and participate in every query.
            let mut ordered = features
                .into_iter()
                .map(|f| (f, f.region.conservative_bounds()))
                .collect::<Vec<_>>();
            ordered.sort_by(|(_, a), (_, b)| match (a, b) {
                (Some(a), Some(b)) => a
                    .min()
                    .x
                    .total_cmp(&b.min().x)
                    .then(a.min().y.total_cmp(&b.min().y)),
                _ => a.is_none().cmp(&b.is_none()),
            });
            let (features, bounds): (Vec<_>, Vec<_>) = ordered.into_iter().unzip();
            let index = NativeRegionSpatialIndex::from_enclosures(bounds, &zero)?;
            for (i, &left) in features.iter().enumerate() {
                if hypersolve::work_budget::exhaustion().is_some() {
                    break;
                }
                for j in index.later_candidates_near(i, &zero)? {
                    if hypersolve::work_budget::exhaustion().is_some() {
                        break;
                    }
                    let right = features[j];
                    if left.net == right.net {
                        continue;
                    }
                    pairs += 1;
                    let Some(overlap) = record_result(
                        findings,
                        intersection_for_check(
                            &left.region,
                            &right.region,
                            CHECK,
                            vec![layer.to_string()],
                        ),
                    ) else {
                        continue;
                    };
                    review_finding(board, CHECK, findings, || {
                        if overlap.try_is_empty()? {
                            return Ok(None);
                        }
                        let shapes = multipolygon_to_shapes_scalar(
                            &overlap.try_to_multipolygon()?,
                            min_area,
                        )?;
                        Ok(Some(Violation::new(
                            CHECK,
                            Severity::Error,
                            vec![layer.to_string()],
                            None,
                            shapes,
                            vec![left.try_location_f64()?, right.try_location_f64()?],
                            Some(format!(
                                "net {:?} overlaps net {:?} on {}; review isolation test, netlist parity, and copper assignment",
                                left.net, right.net, layer
                            )),
                        )))
                    });
                }
            }
        }
        log::trace!(
            "{CHECK}: source={} exact_pairs={pairs} violations={}",
            board.source,
            findings.len()
        );
        Ok(())
    })
}

/// Intersect unplated board drills, then sidecar drills, with named segment
/// and zone material on selected layers. Empty selection includes all layers.
/// The disk uses the native center and half the nonnegative diameter. The
/// record carries no slot path. A nonempty cut requires two finite anchors
/// even if no component exceeds `min_area`. It indicates possible damage,
/// without proving that the net is severed. Failed disks or pairs leave
/// unrelated findings intact unless the shared budget is exhausted.
pub fn same_net_drill_break_readiness(
    board: &BoardModel,
    extra_drills: &[DrillFeature],
    selected_layers: &[String],
    min_area: &Scalar,
) -> Vec<Violation> {
    let drills = board
        .drills
        .iter()
        .chain(extra_drills)
        .filter(|d| !d.plated)
        .collect::<Vec<_>>();
    let copper = selected_copper_features(board, selected_layers)
        .into_iter()
        .filter(|f| f.net.is_some() && matches!(f.kind, CopperKind::Segment | CopperKind::Zone))
        .collect::<Vec<_>>();
    DiskReview::Continuity.review(board, &drills, &copper, &Scalar::zero(), min_area)
}

/// Exercise electrical isolation, mechanical damage and sparse scheduling.
#[cfg(test)]
mod tests {
    use super::{different_net_short_readiness, same_net_drill_break_readiness};
    use crate::LayerMetadata;
    use crate::checks::copper_fixtures::{board_with_copper, copper_line_on_layer};
    use crate::geometry::{polygons_to_profile, rect_polygon};
    use crate::kicad::{CopperFeature, CopperKind, DrillFeature};

    #[test]
    /// Preserve both distinct names on an isolation error.
    fn different_net_short_reports_overlapping_named_nets() {
        let board = board_with_copper(vec![
            pad(Some("A"), [0.0, 0.0], [1.0, 1.0]),
            pad(Some("B"), [0.4, 0.0], [1.0, 1.0]),
        ]);

        let violations =
            different_net_short_readiness(&board, &[], &crate::scalar::scalar("1.0e-9"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "different-net-short-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("A") && message.contains("B"))
        );
    }

    #[test]
    /// Exclude equal names, unknown names, separated material and different layers.
    fn different_net_short_allows_same_net_unnetted_distant_or_other_layer() {
        let same_net = board_with_copper(vec![
            pad(Some("A"), [0.0, 0.0], [1.0, 1.0]),
            pad(Some("A"), [0.4, 0.0], [1.0, 1.0]),
        ]);
        assert!(
            different_net_short_readiness(&same_net, &[], &crate::scalar::scalar("1.0e-9"))
                .is_empty()
        );

        let unnetted = board_with_copper(vec![
            pad(Some("A"), [0.0, 0.0], [1.0, 1.0]),
            pad(None, [0.4, 0.0], [1.0, 1.0]),
        ]);
        assert!(
            different_net_short_readiness(&unnetted, &[], &crate::scalar::scalar("1.0e-9"))
                .is_empty()
        );

        let distant = board_with_copper(vec![
            pad(Some("A"), [0.0, 0.0], [1.0, 1.0]),
            pad(Some("B"), [2.0, 0.0], [1.0, 1.0]),
        ]);
        assert!(
            different_net_short_readiness(&distant, &[], &crate::scalar::scalar("1.0e-9"))
                .is_empty()
        );

        let other_layer = board_with_copper(vec![
            pad(Some("A"), [0.0, 0.0], [1.0, 1.0]),
            pad_on_layer("B.Cu", Some("B"), [0.4, 0.0], [1.0, 1.0]),
        ]);
        assert!(
            different_net_short_readiness(&other_layer, &[], &crate::scalar::scalar("1.0e-9"))
                .is_empty()
        );
    }

    #[test]
    /// Only the selected back layer exposes this short.
    fn different_net_short_respects_selected_layers() {
        let board = board_with_copper(vec![
            pad_on_layer("B.Cu", Some("A"), [0.0, 0.0], [1.0, 1.0]),
            pad_on_layer("B.Cu", Some("B"), [0.4, 0.0], [1.0, 1.0]),
        ]);

        assert!(
            different_net_short_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
        assert_eq!(
            different_net_short_readiness(
                &board,
                &["B.Cu".to_string()],
                &crate::scalar::scalar("1.0e-9")
            )
            .len(),
            1
        );
    }

    #[test]
    /// Find one overlapping pair within the sparse fixture time bound.
    fn different_net_short_culls_large_sparse_feature_sets() {
        let mut copper = Vec::new();
        for index in 0..900 {
            copper.push(pad(
                Some(&format!("N{index}")),
                [10.0 + index as f64 * 2.0, 10.0],
                [0.5, 0.5],
            ));
        }
        copper.push(pad(Some("A"), [0.0, 0.0], [1.0, 1.0]));
        copper.push(pad(Some("B"), [0.4, 0.0], [1.0, 1.0]));
        let board = board_with_copper(copper);

        let start = std::time::Instant::now();
        let violations =
            different_net_short_readiness(&board, &[], &crate::scalar::scalar("1.0e-9"));

        assert_eq!(violations.len(), 1);
        assert!(
            start.elapsed() < std::time::Duration::from_secs(2),
            "different-net short checks should cull distant copper by bounds"
        );
    }

    #[test]
    /// Flag an unplated disk passing through a named trace.
    fn same_net_drill_break_reports_npth_cutting_segment() {
        let mut board = board_with_copper(vec![segment("SIG", [-1.0, 0.0], [1.0, 0.0], 0.30)]);
        board.drills = vec![npth([0.0, 0.0], 0.60)];

        let violations =
            same_net_drill_break_readiness(&board, &[], &[], &crate::scalar::scalar("1.0e-9"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "same-net-drill-break-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("SIG"))
        );
    }

    #[test]
    /// Allow an external mechanical drill to flag front-zone material.
    fn same_net_drill_break_reports_sidecar_drill_cutting_zone() {
        let board = board_with_copper(vec![zone("PWR", [0.0, 0.0], [2.0, 2.0])]);
        let sidecar_drills = vec![npth([0.0, 0.0], 0.75)];

        let violations = same_net_drill_break_readiness(
            &board,
            &sidecar_drills,
            &[],
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].layers, vec!["F.Cu"]);
    }

    #[test]
    /// Exclude plated holes, unnetted lands, remote traces and filtered layers.
    fn same_net_drill_break_allows_plated_unnetted_pads_distant_or_selected_out() {
        let mut plated = board_with_copper(vec![segment("SIG", [-1.0, 0.0], [1.0, 0.0], 0.30)]);
        plated.drills = vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.0),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.60"),
            net: Some("SIG".to_string()),
            plated: true,
        }];
        assert!(
            same_net_drill_break_readiness(&plated, &[], &[], &crate::scalar::scalar("1.0e-9"))
                .is_empty()
        );

        let mut unnetted_pad = board_with_copper(vec![pad(None, [0.0, 0.0], [1.0, 1.0])]);
        unnetted_pad.drills = vec![npth([0.0, 0.0], 0.60)];
        assert!(
            same_net_drill_break_readiness(
                &unnetted_pad,
                &[],
                &[],
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );

        let mut distant = board_with_copper(vec![segment("SIG", [2.0, 0.0], [3.0, 0.0], 0.30)]);
        distant.drills = vec![npth([0.0, 0.0], 0.60)];
        assert!(
            same_net_drill_break_readiness(&distant, &[], &[], &crate::scalar::scalar("1.0e-9"))
                .is_empty()
        );

        let mut selected_out = board_with_copper(vec![segment_on_layer(
            "B.Cu",
            "SIG",
            [-1.0, 0.0],
            [1.0, 0.0],
            0.30,
        )]);
        selected_out.drills = vec![npth([0.0, 0.0], 0.60)];
        assert!(
            same_net_drill_break_readiness(
                &selected_out,
                &[],
                &["F.Cu".to_string()],
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
    }

    #[test]
    /// Keep one cut within the time bound among nine hundred distant traces.
    fn same_net_drill_break_culls_large_sparse_feature_sets() {
        let mut copper = Vec::new();
        for index in 0..900 {
            let y = 5.0 + index as f64;
            copper.push(segment(&format!("N{index}"), [10.0, y], [12.0, y], 0.20));
        }
        copper.push(segment("SIG", [-1.0, 0.0], [1.0, 0.0], 0.30));
        let mut board = board_with_copper(copper);
        board.drills = vec![npth([0.0, 0.0], 0.60)];

        let start = std::time::Instant::now();
        let violations =
            same_net_drill_break_readiness(&board, &[], &[], &crate::scalar::scalar("1.0e-9"));

        assert_eq!(violations.len(), 1);
        assert!(
            start.elapsed() < std::time::Duration::from_secs(2),
            "continuity drill-break checks should cull distant copper by bounds"
        );
    }

    #[test]
    /// Avoid constructing two thousand remote disks before the one actual cut.
    fn same_net_drill_break_culls_large_sparse_drill_fields() {
        let mut board = board_with_copper(vec![segment("SIG", [-1.0, 0.0], [1.0, 0.0], 0.30)]);
        board.drills = (0..2_000)
            .map(|index| npth([10.0 + index as f64 * 2.0, 10.0], 0.60))
            .collect();
        board.drills.push(npth([0.0, 0.0], 0.60));

        let start = std::time::Instant::now();
        let violations =
            same_net_drill_break_readiness(&board, &[], &[], &crate::scalar::scalar("1.0e-9"));

        assert_eq!(violations.len(), 1);
        assert!(
            start.elapsed() < std::time::Duration::from_secs(2),
            "continuity drill-break checks should not build exact keepout CSG for distant drills"
        );
    }

    /// Place a routed segment on the front layer.
    fn segment(net: &str, start: [f64; 2], end: [f64; 2], width: f64) -> CopperFeature {
        segment_on_layer("F.Cu", net, start, end, width)
    }

    /// Build a test trace with a midpoint marker on the selected layer.
    fn segment_on_layer(
        layer: &str,
        net: &str,
        start: [f64; 2],
        end: [f64; 2],
        width: f64,
    ) -> CopperFeature {
        copper_line_on_layer(net, CopperKind::Segment, layer, start, end, width)
    }

    /// Center a rectangular named zone on its report anchor.
    fn zone(net: &str, location: [f64; 2], size: [f64; 2]) -> CopperFeature {
        CopperFeature {
            layer: "F.Cu".to_string(),
            net: Some(net.to_string()),
            kind: CopperKind::Zone,
            location: [
                crate::geometry::exact_real(location[0]),
                crate::geometry::exact_real(location[1]),
            ],
            region: polygons_to_profile(
                vec![rect_polygon(location, size, 0.0)],
                Some(LayerMetadata {
                    name: "zone".to_string(),
                }),
            ),
        }
    }

    /// Place a possibly unnamed pad on front copper.
    fn pad(net: Option<&str>, location: [f64; 2], size: [f64; 2]) -> CopperFeature {
        pad_on_layer("F.Cu", net, location, size)
    }

    /// Retain the optional net label and exact center of a rectangular pad.
    fn pad_on_layer(
        layer: &str,
        net: Option<&str>,
        location: [f64; 2],
        size: [f64; 2],
    ) -> CopperFeature {
        CopperFeature {
            layer: layer.to_string(),
            net: net.map(str::to_string),
            kind: CopperKind::Pad,
            location: [
                crate::geometry::exact_real(location[0]),
                crate::geometry::exact_real(location[1]),
            ],
            region: polygons_to_profile(
                vec![rect_polygon(location, size, 0.0)],
                Some(LayerMetadata {
                    name: "pad".to_string(),
                }),
            ),
        }
    }

    /// Build a mechanical hole from the supplied center and full diameter.
    fn npth(location: [f64; 2], diameter: f64) -> DrillFeature {
        DrillFeature {
            location: [
                crate::geometry::exact_real(location[0]),
                crate::geometry::exact_real(location[1]),
            ],
            diameter: crate::geometry::exact_real(diameter),
            net: None,
            plated: false,
        }
    }
}
