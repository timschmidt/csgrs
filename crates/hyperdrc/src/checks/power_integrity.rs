//! Screen selected copper for power pad support and via return paths.
//!
//! Power hints include ASCII substrings such as VIN, VBUS and 3V3. Ground
//! names and suffixes take precedence. An empty layer list selects all layers.
//! Each query stays on the source layer. The native index keeps candidates
//! when an enclosure or radius cannot be projected to finite coordinates.
//! Another certified match can settle an unresolved existence query.
//! Otherwise a required measurement, budget or output failure produces
//! layer-specific geometry uncertainty and leaves other findings intact.
//!
//! These layout heuristics cannot certify connectivity, ampacity, temperature
//! rise or loop area. Boundary separation can be positive inside a pour.

use super::board::{looks_ground_net, looks_high_current_net, selected_copper_features};
use super::distance::region_boundaries_within;
use super::geometry_result_for_check;
use super::measurements::{any_match, minimum_bounding_dimension};
use super::spatial::NativeRegionSpatialIndex;
use crate::Scalar;
use crate::kicad::{BoardModel, CopperFeature, CopperKind};
use crate::report::{Severity, Violation};
use crate::scalar::try_compare;

/// Select named power candidates, excluding ground suffixes even after a power hint.
fn power_net(feature: &CopperFeature) -> Option<&str> {
    feature
        .net
        .as_deref()
        .filter(|net| looks_high_current_net(net) && !looks_ground_net(net))
}

/// Warn when a likely power pad lacks local same-net copper support.
///
/// Within `support_distance` millimeters of the pad boundary, accept any
/// zone boundary, at least `minimum_parallel_vias` via entries or a segment
/// whose shorter axis-aligned span reaches `minimum_entry_width` millimeters.
/// Both comparisons include equality. The width proxy can overstate local
/// width. The maximum starts at zero even with no segments. A nonpositive
/// preferred width or zero required vias therefore disables warnings.
/// See the module documentation for layer selection and failure handling.
pub fn power_pad_entry_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    support_distance: &Scalar,
    minimum_entry_width: &Scalar,
    minimum_parallel_vias: usize,
) -> Vec<Violation> {
    /// Identify the power pad review when nearby zones, vias and segment widths
    /// fail to establish adequate same-net support.
    const CHECK: &str = "power-pad-entry-readiness";
    // A proved zero baseline can settle the rule even when a candidate
    // is unavailable. Otherwise retain all independent support alternatives.
    if minimum_parallel_vias == 0
        || try_compare(&Scalar::zero(), minimum_entry_width).is_ok_and(|order| order.is_ge())
    {
        return Vec::new();
    }
    let features = selected_copper_features(board, selected_layers);
    crate::checks::run_geometry_check(CHECK, &[&board.source], || {
        let feature_index = NativeRegionSpatialIndex::new(
            features.iter().map(|feature| &feature.region),
            support_distance,
        )?;
        let mut candidate_pads = 0usize;
        let mut candidate_supports = 0usize;
        let mut exact_supports = 0usize;
        let mut violations = Vec::new();

        for pad in features
            .iter()
            .copied()
            .filter(|feature| feature.kind == CopperKind::Pad)
        {
            let Some(net) = power_net(pad) else {
                continue;
            };
            candidate_pads += 1;
            let candidates = feature_index.candidates_near(&pad.region, support_distance)?;
            candidate_supports += candidates.len();
            let mut via_count = 0usize;
            let mut maximum_width = Scalar::zero();
            let supported = any_match(candidates, |index| {
                let feature = features[index];
                if feature.layer != pad.layer
                    || feature.net != pad.net
                    || !matches!(
                        feature.kind,
                        CopperKind::Zone | CopperKind::Via | CopperKind::Segment
                    )
                {
                    return Ok(false);
                }
                exact_supports += 1;
                if !region_boundaries_within(&pad.region, &feature.region, support_distance)? {
                    return Ok(false);
                }
                match feature.kind {
                    CopperKind::Zone => Ok(true),
                    CopperKind::Via => {
                        via_count += 1;
                        Ok(via_count >= minimum_parallel_vias)
                    }
                    CopperKind::Segment => {
                        let Some(width) = minimum_bounding_dimension(&feature.region)? else {
                            return Ok(false);
                        };
                        if try_compare(&width, minimum_entry_width)?.is_ge() {
                            return Ok(true);
                        }
                        if try_compare(&width, &maximum_width)?.is_gt() {
                            maximum_width = width;
                        }
                        Ok(false)
                    }
                    CopperKind::Pad | CopperKind::Artwork => Ok(false),
                }
            });
            let warning = supported.and_then(|found| {
                if found || try_compare(&maximum_width, minimum_entry_width)?.is_ge() {
                    return Ok(None);
                }
                pad.try_location_f64().map(Some)
            });
            let Some(Some(location)) =
                geometry_result_for_check(warning, CHECK, &[&pad.layer], &mut violations)
            else {
                continue;
            };
            violations.push(Violation::new(
            CHECK, Severity::Warning, vec![pad.layer.clone()], None, Vec::new(), vec![location],
            Some(format!(
                "likely high-current pad on net {net} has no local same-net pour, only {via_count} nearby same-net via(s), and widest entry segment {maximum_width:.6} below preferred width {minimum_entry_width:.6}; review connector/regulator pad current density and copper spreading"
            )),
        ));
        }

        log::trace!(
            "power pad entry readiness: source={} features={} buckets={} candidate_pads={} candidate_supports={} exact_support_checks={} selected_layers={} support_distance={:.6} min_width={:.6} min_vias={} violations={}",
            board.source,
            features.len(),
            feature_index.bucket_count(),
            candidate_pads,
            candidate_supports,
            exact_supports,
            selected_layers.len(),
            support_distance,
            minimum_entry_width,
            minimum_parallel_vias,
            violations.len()
        );
        debug_assert!(exact_supports <= candidate_supports);

        Ok(violations)
    })
}

/// Warn when a likely power via lacks a same-layer ground return.
///
/// Any selected ground feature with a boundary at most `return_distance`
/// millimeters from the via boundary establishes proximity. Via center
/// pitch and current sharing are separate checks. See the module
/// documentation for inferred names, nested copper and query failures.
pub fn power_via_return_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    return_distance: &Scalar,
) -> Vec<Violation> {
    /// Label missing or uncertain same-layer ground proximity for a likely power
    /// via, using copper boundaries to measure the gap.
    const CHECK: &str = "power-via-return-readiness";
    let features = selected_copper_features(board, selected_layers);
    let return_features = features
        .iter()
        .copied()
        .filter(|feature| feature.net.as_deref().is_some_and(looks_ground_net))
        .collect::<Vec<_>>();
    crate::checks::run_geometry_check(CHECK, &[&board.source], || {
        let return_index = NativeRegionSpatialIndex::new(
            return_features.iter().map(|feature| &feature.region),
            return_distance,
        )?;
        let mut candidate_vias = 0usize;
        let mut candidate_returns = 0usize;
        let mut exact_returns = 0usize;
        let mut violations = Vec::new();

        for via in features
            .iter()
            .copied()
            .filter(|feature| feature.kind == CopperKind::Via)
        {
            let Some(net) = power_net(via) else {
                continue;
            };
            candidate_vias += 1;
            let candidates = return_index.candidates_near(&via.region, return_distance)?;
            candidate_returns += candidates.len();
            let has_return = any_match(candidates, |index| {
                let feature = return_features[index];
                if feature.layer != via.layer {
                    return Ok(false);
                }
                exact_returns += 1;
                region_boundaries_within(&via.region, &feature.region, return_distance)
            });
            let warning = has_return.and_then(|found| {
                if found {
                    return Ok(None);
                }
                via.try_location_f64().map(Some)
            });
            let Some(Some(location)) =
                geometry_result_for_check(warning, CHECK, &[&via.layer], &mut violations)
            else {
                continue;
            };
            violations.push(Violation::new(
            CHECK, Severity::Warning, vec![via.layer.clone()], None, Vec::new(), vec![location],
            Some(format!(
                "likely high-current via on net {net} has no parsed same-layer ground return copper within {return_distance:.6}; review power-loop area, decoupling return, and stitching intent"
            )),
        ));
        }

        log::trace!(
            "power via return readiness: source={} candidate_vias={} return_features={} return_buckets={} candidate_returns={} exact_return_checks={} selected_layers={} return_distance={:.6} violations={}",
            board.source,
            candidate_vias,
            return_features.len(),
            return_index.bucket_count(),
            candidate_returns,
            exact_returns,
            selected_layers.len(),
            return_distance,
            violations.len()
        );
        debug_assert!(exact_returns <= candidate_returns);

        Ok(violations)
    })
}

#[cfg(test)]
/// Exercise support alternatives, exact distance thresholds and local failures.
mod tests {
    use super::*;
    use crate::LayerMetadata;
    use crate::geometry::{circle_polygon, line_polygon, polygons_to_profile, rect_polygon};

    /// Keep the supplied copper order on a board without outline or drill rules.
    fn board(copper: Vec<CopperFeature>) -> BoardModel {
        BoardModel {
            source: "unit".to_string(),
            copper,
            drills: Vec::new(),
            board_outline: None,
            panel_features: None,
        }
    }

    /// Use an axis-aligned rectangular pad and its authored center on front copper.
    fn pad(net: &str, location: [f64; 2], size: [f64; 2]) -> CopperFeature {
        CopperFeature {
            layer: "F.Cu".to_string(),
            net: Some(net.to_string()),
            kind: CopperKind::Pad,
            location: [
                crate::geometry::exact_real(location[0]),
                crate::geometry::exact_real(location[1]),
            ],
            region: polygons_to_profile(
                vec![rect_polygon(location, size, 0.0)],
                Some(LayerMetadata {
                    name: "test pad".to_string(),
                }),
            ),
        }
    }

    /// Stroke a valid line and retain its midpoint as the report anchor.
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

    /// Represent a rectangular pour with a closed front-layer boundary.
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
                    name: "test zone".to_string(),
                }),
            ),
        }
    }

    /// Approximate a radius 0.10 mm via with a 32-sided front-layer polygon.
    fn via(net: &str, location: [f64; 2]) -> CopperFeature {
        CopperFeature {
            layer: "F.Cu".to_string(),
            net: Some(net.to_string()),
            kind: CopperKind::Via,
            location: [
                crate::geometry::exact_real(location[0]),
                crate::geometry::exact_real(location[1]),
            ],
            region: polygons_to_profile(
                vec![circle_polygon(location, 0.10, 32)],
                Some(LayerMetadata {
                    name: "test via".to_string(),
                }),
            ),
        }
    }

    /// Place two unit squares with exactly one millimeter between their boundaries.
    fn unit_gap(target: CopperKind) -> BoardModel {
        let mut source = pad("VIN", [0., 0.], [1., 1.]);
        source.kind = target;
        let mut other = zone("VIN", [2., 0.], [1., 1.]);
        if target == CopperKind::Via {
            other.net = Some("VIN_GND".into());
        } else {
            other.kind = CopperKind::Segment;
        }
        board(vec![source, other])
    }

    /// Use the same closed gap and unit width for the two support predicates.
    fn review(board: &BoardModel, radius: &Scalar) -> Vec<Violation> {
        if board.copper[0].kind == CopperKind::Via {
            power_via_return_readiness(board, &[], radius)
        } else {
            power_pad_entry_readiness(board, &[], radius, &1.into(), 2)
        }
    }

    /// A certified distance still decides support beyond finite binary64 range.
    #[test]
    fn power_pad_entry_accepts_unprojectable_radius() {
        assert!(review(&unit_gap(CopperKind::Pad), &crate::scalar::scalar("1e400")).is_empty());
    }

    /// Neither an oversized return radius nor a non-reportable anchor can hide a match.
    #[test]
    fn power_via_return_accepts_unprojectable_radius() {
        let mut board = unit_gap(CopperKind::Via);
        board.copper[0].location[0] = crate::scalar::scalar("1e400");
        assert!(review(&board, &crate::scalar::scalar("1e400")).is_empty());
    }

    /// Width equality passes only with a proof, even inside an approximate preview.
    #[test]
    fn power_pad_entry_requires_width_evidence() {
        let board = unit_gap(CopperKind::Pad);
        let limit = Scalar::one() + crate::test_support::terminal_zero(Scalar::zero());
        let verify = || {
            let findings = power_pad_entry_readiness(&board, &[], &1.into(), &limit, 2);
            assert_eq!(findings.len(), 1);
            assert_eq!(findings[0].check(), "geometry-uncertainty");
            assert_eq!(findings[0].layers(), ["F.Cu"]);
            assert!(review(&board, &1.into()).is_empty());
            assert_eq!(
                power_pad_entry_readiness(&board, &[], &1.into(), &2.into(), 2)[0].check(),
                "power-pad-entry-readiness"
            );
        };
        verify();
        hypercurve::CurvePreviewOptions::try_approximate_512(1., 1.)
            .unwrap()
            .evaluate(verify);
    }

    /// One failed candidate cannot prove absence. A separate witness proves existence.
    #[test]
    fn power_support_requires_decisive_candidates() {
        for kind in [CopperKind::Pad, CopperKind::Via] {
            let mut board = unit_gap(kind);
            let witness = board.copper[1].clone();
            board.copper[1].region = witness
                .region
                .clone()
                .with_exact_construction_error("missing support");
            let findings = review(&board, &1.into());
            assert_eq!(findings.len(), 1);
            assert_eq!(findings[0].check(), "geometry-uncertainty");
            assert_eq!(findings[0].layers(), ["F.Cu"]);
            board.copper.push(witness);
            assert!(review(&board, &1.into()).is_empty());
            board.copper.swap(1, 2);
            assert!(review(&board, &1.into()).is_empty());
        }
    }

    /// Preserve neighboring warnings when one required report anchor is unavailable.
    #[test]
    fn power_support_retains_independent_findings() {
        for (kind, check) in [
            (CopperKind::Pad, "power-pad-entry-readiness"),
            (CopperKind::Via, "power-via-return-readiness"),
        ] {
            let mut board = unit_gap(kind);
            board.copper.truncate(1);
            for x in [crate::scalar::scalar("1e400"), 4.into()] {
                let mut feature = board.copper[0].clone();
                feature.location[0] = x;
                board.copper.push(feature);
            }
            let findings = review(&board, &1.into());
            assert_eq!(findings.len(), 3);
            assert_eq!(findings[0].check(), check);
            assert_eq!(findings[0].locations(), [[0., 0.]]);
            assert_eq!(findings[1].check(), "geometry-uncertainty");
            assert_eq!(findings[1].layers(), ["F.Cu"]);
            assert_eq!(findings[2].check(), check);
            assert_eq!(findings[2].locations(), [[4., 0.]]);
        }
    }

    /// Boundary distance is inclusive and independent of layer-external copper.
    #[test]
    fn power_support_uses_closed_same_layer_boundaries() {
        for kind in [CopperKind::Pad, CopperKind::Via] {
            let mut board = unit_gap(kind);
            assert!(review(&board, &1.into()).is_empty());
            assert_eq!(
                review(&board, &crate::scalar::scalar("0.9999999999999999999")).len(),
                1
            );
            board.copper[1].layer = "B.Cu".into();
            assert_eq!(review(&board, &1.into()).len(), 1);
            board.copper[1] = zone(
                if kind == CopperKind::Pad {
                    "VIN"
                } else {
                    "GND"
                },
                [0., 0.],
                [5., 5.],
            );
            assert_eq!(review(&board, &1.into()).len(), 1);
            assert!(review(&board, &2.into()).is_empty());
        }
    }

    /// Warming both queries never authorizes reuse during work denial or poisons a retry.
    #[test]
    fn power_support_observes_budget_and_retry() {
        for kind in [CopperKind::Pad, CopperKind::Via] {
            let board = unit_gap(kind);
            assert!(review(&board, &1.into()).is_empty());
            let denied = hypercurve::evaluate_with_budget(
                crate::PREDICATE_POLICY,
                hypercurve::WorkBudget::ZERO,
                || {
                    crate::test_support::deny_refinement();
                    let findings = review(&board, &1.into());
                    assert_eq!(findings.len(), 1);
                    assert_eq!(findings[0].check(), "geometry-uncertainty");
                    assert_eq!(findings[0].layers(), ["F.Cu"]);
                    assert!(findings[0].message().unwrap().contains("budget"));
                },
            );
            assert!(denied.result.is_err());
            assert!(review(&board, &1.into()).is_empty());
        }
    }

    /// A disabled entry rule needs no support geometry. A zone also suffices
    /// when another candidate has an undecided width.
    #[test]
    fn power_pad_entry_accepts_independent_support() {
        let mut board = unit_gap(CopperKind::Pad);
        let limit = Scalar::one() + crate::test_support::terminal_zero(Scalar::zero());
        board.copper.push(zone("VIN", [2., 0.], [1., 1.]));
        assert!(power_pad_entry_readiness(&board, &[], &1.into(), &limit, 2).is_empty());
        board.copper.pop();
        let segment = &mut board.copper[1];
        segment.region = segment
            .region
            .clone()
            .with_exact_construction_error("unavailable");
        assert!(power_pad_entry_readiness(&board, &[], &1.into(), &limit, 0).is_empty());
        assert!(power_pad_entry_readiness(&board, &[], &1.into(), &0.into(), 2).is_empty());
    }

    /// A single narrow segment cannot carry the preferred entry width.
    #[test]
    fn power_pad_entry_reports_unsupported_high_current_pad() {
        let board = board(vec![
            pad("VIN", [0.0, 0.0], [1.0, 1.0]),
            segment("VIN", [0.5, 0.0], [2.0, 0.0], 0.12),
        ]);

        let violations = power_pad_entry_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.20"),
            &crate::scalar::scalar("0.30"),
            2,
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check(), "power-pad-entry-readiness");
    }

    /// Exercise each independent support witness on a separate board.
    #[test]
    fn power_pad_entry_allows_pour_wide_segment_or_parallel_vias() {
        let poured = board(vec![
            pad("VIN", [0.0, 0.0], [1.0, 1.0]),
            zone("VIN", [0.7, 0.0], [1.0, 1.0]),
        ]);
        let wide = board(vec![
            pad("VIN", [0.0, 0.0], [1.0, 1.0]),
            segment("VIN", [0.5, 0.0], [2.0, 0.0], 0.40),
        ]);
        let vias = board(vec![
            pad("VIN", [0.0, 0.0], [1.0, 1.0]),
            via("VIN", [0.2, 0.0]),
            via("VIN", [-0.2, 0.0]),
        ]);

        assert!(
            power_pad_entry_readiness(
                &poured,
                &[],
                &crate::scalar::scalar("0.20"),
                &crate::scalar::scalar("0.30"),
                2,
            )
            .is_empty()
        );
        assert!(
            power_pad_entry_readiness(
                &wide,
                &[],
                &crate::scalar::scalar("0.20"),
                &crate::scalar::scalar("0.30"),
                2,
            )
            .is_empty()
        );
        assert!(
            power_pad_entry_readiness(
                &vias,
                &[],
                &crate::scalar::scalar("0.20"),
                &crate::scalar::scalar("0.30"),
                2,
            )
            .is_empty()
        );
    }

    /// Ground and logic pads fall outside the inferred power selection.
    #[test]
    fn power_pad_entry_ignores_ground_and_low_current_pads() {
        let board = board(vec![
            pad("GND", [0.0, 0.0], [1.0, 1.0]),
            pad("GPIO_LED", [2.0, 0.0], [1.0, 1.0]),
        ]);

        let violations = power_pad_entry_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.20"),
            &crate::scalar::scalar("0.30"),
            2,
        );

        assert!(violations.is_empty());
    }

    /// Filtering to the back layer excludes the unsupported front pad.
    #[test]
    fn power_pad_entry_respects_selected_layers() {
        let board = board(vec![pad("VIN", [0.0, 0.0], [1.0, 1.0])]);

        let violations = power_pad_entry_readiness(
            &board,
            &[String::from("B.Cu")],
            &crate::scalar::scalar("0.20"),
            &crate::scalar::scalar("0.30"),
            2,
        );

        assert!(violations.is_empty());
    }

    /// Reject two thousand distant traces within the sparse search budget.
    #[test]
    fn power_pad_entry_culls_sparse_support_features() {
        let mut copper = vec![pad("VIN", [0.0, 0.0], [1.0, 1.0])];
        for index in 0..2_000 {
            copper.push(segment(
                "VIN",
                [
                    100.0 + (index % 100) as f64 * 2.0,
                    100.0 + (index / 100) as f64 * 2.0,
                ],
                [
                    101.0 + (index % 100) as f64 * 2.0,
                    100.0 + (index / 100) as f64 * 2.0,
                ],
                0.50,
            ));
        }
        let board = board(copper);

        let started = std::time::Instant::now();
        let violations = power_pad_entry_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.20"),
            &crate::scalar::scalar("0.30"),
            2,
        );

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "power-pad entry should index sparse support features before exact distance review"
        );
    }

    /// A remote ground trace leaves the local via unsupported.
    #[test]
    fn power_via_return_reports_high_current_via_without_return() {
        let board = board(vec![
            via("VIN", [0.0, 0.0]),
            segment("GND", [2.0, 0.0], [3.0, 0.0], 0.20),
        ]);

        let violations = power_via_return_readiness(&board, &[], &crate::scalar::scalar("0.50"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check(), "power-via-return-readiness");
    }

    /// A nearby trace can provide a return without another via.
    #[test]
    fn power_via_return_allows_nearby_ground_return() {
        let board = board(vec![
            via("VIN", [0.0, 0.0]),
            segment("GND", [0.25, 0.0], [1.0, 0.0], 0.20),
        ]);

        let violations = power_via_return_readiness(&board, &[], &crate::scalar::scalar("0.50"));

        assert!(violations.is_empty());
    }

    /// Only the selected power via requires a return.
    #[test]
    fn power_via_return_ignores_low_current_ground_or_selected_out_vias() {
        let board = board(vec![
            via("GPIO_LED", [0.0, 0.0]),
            via("GND", [1.0, 0.0]),
            via("VIN", [2.0, 0.0]),
        ]);

        assert_eq!(
            power_via_return_readiness(&board, &[], &crate::scalar::scalar("0.50")).len(),
            1
        );
        assert!(
            power_via_return_readiness(
                &board,
                &[String::from("B.Cu")],
                &crate::scalar::scalar("0.50"),
            )
            .is_empty()
        );
    }

    /// Reject a large distant ground field without exhausting the time allowance.
    #[test]
    fn power_via_return_culls_sparse_return_features() {
        let mut copper = vec![via("VIN", [0.0, 0.0])];
        for index in 0..2_000 {
            copper.push(segment(
                "GND",
                [
                    100.0 + (index % 100) as f64 * 2.0,
                    100.0 + (index / 100) as f64 * 2.0,
                ],
                [
                    101.0 + (index % 100) as f64 * 2.0,
                    100.0 + (index / 100) as f64 * 2.0,
                ],
                0.20,
            ));
        }
        let board = board(copper);

        let started = std::time::Instant::now();
        let violations = power_via_return_readiness(&board, &[], &crate::scalar::scalar("0.50"));

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "power-via return should index sparse ground returns before exact distance review"
        );
    }
}
