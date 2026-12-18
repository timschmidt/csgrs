//! Count tooling holes and registration targets and check their boundary gaps.

use crate::checks::outline::{axis_aligned_outline_rect, feature_bounds_inside_rect_margin};
use crate::checks::spatial::native_radius_upper;
use crate::checks::{geometry_result_for_check, measurements, review_board};
use crate::kicad::{BoardModel, DrillFeature};
use crate::report::{Severity, Violation};
use crate::{LayerMetadata, PcbRegion, Scalar};
use std::collections::BTreeMap;

/// Count non-plated board and sidecar holes in the inclusive diameter
/// interval, including repeated records. Fewer than two prompt review.
/// With an outline, independently warn on each eligible circular boundary
/// strictly closer than `edge_clearance` to an outline boundary. This is
/// a boundary gap, so an exterior hole can still clear the threshold.
/// An unavailable classification prevents a shortfall count. A failed
/// disk, gap or marker leaves independent findings intact.
pub fn tooling_hole_readiness(
    board: &BoardModel,
    extra_drills: &[DrillFeature],
    minimum_diameter: &Scalar,
    maximum_diameter: &Scalar,
    edge_clearance: &Scalar,
) -> Vec<Violation> {
    /// Tie both the non-plated hole count and the edge clearance of each tooling
    /// hole candidate to one registration check.
    const CHECK: &str = "tooling-hole-readiness";
    review_board(board, CHECK, |findings| {
        let sources = [board.source.as_str()];
        let mut candidates = Vec::new();
        for drill in board
            .drills
            .iter()
            .chain(extra_drills)
            .filter(|d| !d.plated)
        {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            let excluded = measurements::any_match(
                [
                    (&drill.diameter, minimum_diameter),
                    (maximum_diameter, &drill.diameter),
                ],
                |(a, b)| Ok(crate::scalar::try_compare(a, b)?.is_lt()),
            );
            if geometry_result_for_check(excluded, CHECK, &sources, findings) == Some(false) {
                candidates.push(drill);
            }
        }
        if candidates.len() < 2 && findings.is_empty() {
            let markers = candidates
                .iter()
                .map(|drill| drill.try_location_f64())
                .collect::<Result<Vec<_>, _>>();
            if let Some(markers) = geometry_result_for_check(markers, CHECK, &sources, findings) {
                findings.push(Violation::new(
                    CHECK,
                    Severity::Warning,
                    vec!["tooling-holes".into()],
                    None,
                    Vec::new(),
                    markers,
                    Some(format!(
                        "found {} likely tooling hole(s); assembly panels usually need at least two non-plated tooling holes between {minimum_diameter:#.6} and {maximum_diameter:#.6}",
                        candidates.len(),
                        minimum_diameter = minimum_diameter.diagnostic_decimal(-256),
                        maximum_diameter = maximum_diameter.diagnostic_decimal(-256),
                    )),
                ));
            }
        }
        let mut edge_checks = 0;
        if let Some(outline) = &board.board_outline {
            for drill in &candidates {
                if hypersolve::work_budget::exhaustion().is_some() {
                    break;
                }
                edge_checks += 1;
                let radius = crate::scalar::half(&drill.diameter);
                let Some(circle) = geometry_result_for_check(
                    crate::geometry::circle_region(&drill.location, &radius),
                    CHECK,
                    &sources,
                    findings,
                ) else {
                    continue;
                };
                let disk = PcbRegion::new(
                    circle,
                    Some(LayerMetadata {
                        name: "tooling hole".into(),
                    }),
                );
                let Some(edge_gap) = super::short_gap(
                    &disk,
                    outline,
                    edge_clearance,
                    CHECK,
                    &board.source,
                    findings,
                ) else {
                    continue;
                };
                let Some(marker) =
                    geometry_result_for_check(drill.try_location_f64(), CHECK, &sources, findings)
                else {
                    continue;
                };
                findings.push(Violation::new(
                    CHECK,
                    Severity::Warning,
                    vec!["tooling-holes".into()],
                    None,
                    Vec::new(),
                    vec![marker],
                    Some(format!(
                        "likely tooling hole is {edge_gap:#.6} from board edge, below fixture edge clearance {edge_clearance:#.6}",
                        edge_gap = edge_gap.diagnostic_decimal(-256),
                        edge_clearance = edge_clearance.diagnostic_decimal(-256),
                    )),
                ));
            }
        }
        log::trace!(
            "tooling-hole readiness: source={} board_drills={} extra_drills={} candidates={} edge_checks={} minimum_diameter={:#.6} maximum_diameter={:#.6} edge_clearance={:#.6} violations={}",
            board.source,
            board.drills.len(),
            extra_drills.len(),
            candidates.len(),
            edge_checks,
            minimum_diameter.diagnostic_decimal(-256),
            maximum_diameter.diagnostic_decimal(-256),
            edge_clearance.diagnostic_decimal(-256),
            findings.len()
        );
        Ok(())
    })
}

/// Review the selected front and back copper layers represented on
/// the board. If neither is present, review layers with possible
/// targets. An empty selection admits every layer. Targets are unnamed
/// pads with both native box spans in [0.5, 2.5] and a short-to-long
/// ratio of at least 0.75. This proxy cannot prove optical suitability.
///
/// Warn below two targets on a layer and for each target with boundary
/// gap strictly below `edge_clearance` when an outline exists. Unresolved
/// eligibility blocks a shortfall count on that layer. Other layers and
/// certified targets retain their individual findings.
pub fn fiducial_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    edge_clearance: &Scalar,
) -> Vec<Violation> {
    /// Identify per-layer registration target counts, edge warnings and failures
    /// to classify or measure a potential fiducial.
    const CHECK: &str = "fiducial-readiness";
    review_board(board, CHECK, |findings| {
        let mut layers = BTreeMap::new();
        for feature in super::selected_copper_features(board, selected_layers) {
            layers
                .entry(feature.layer.as_str())
                .or_insert_with(Vec::new)
                .push(feature);
        }
        let outer = |layer: &str| matches!(layer, "F.Cu" | "B.Cu");
        let has_outer = layers.keys().any(|layer| outer(layer));
        let rect = board
            .board_outline
            .as_ref()
            .and_then(axis_aligned_outline_rect);
        let margin = native_radius_upper(edge_clearance);
        let mut target_layers = 0;
        let mut edges = 0;
        let mut rejected = 0;
        let mut measured = 0;
        for (layer, features) in layers {
            if has_outer && !outer(layer) {
                continue;
            }
            let before = findings.len();
            let mut targets = Vec::new();
            for feature in features {
                if hypersolve::work_budget::exhaustion().is_some() {
                    break;
                }
                if geometry_result_for_check(
                    measurements::likely_fiducial(feature),
                    CHECK,
                    &[layer],
                    findings,
                ) == Some(true)
                {
                    targets.push(feature);
                }
            }
            target_layers += usize::from(!targets.is_empty());
            if targets.len() < 2 && (has_outer || !targets.is_empty()) && findings.len() == before {
                let markers = targets
                    .iter()
                    .map(|f| f.try_location_f64())
                    .collect::<Result<Vec<_>, _>>();
                if let Some(markers) = geometry_result_for_check(markers, CHECK, &[layer], findings)
                {
                    findings.push(Violation::new(
                        CHECK,
                        Severity::Warning,
                        vec![layer.into()],
                        None,
                        Vec::new(),
                        markers,
                        Some(format!("layer {layer} has {} likely fiducial(s); assembly usually expects at least two per populated side", targets.len())),
                    ));
                }
            }
            let Some(outline) = &board.board_outline else {
                continue;
            };
            for target in targets {
                if hypersolve::work_budget::exhaustion().is_some() {
                    break;
                }
                edges += 1;
                if rect
                    .as_ref()
                    .is_some_and(|r| feature_bounds_inside_rect_margin(target, r, margin))
                {
                    rejected += 1;
                    continue;
                }
                measured += 1;
                let Some(gap) = super::short_gap(
                    &target.region,
                    outline,
                    edge_clearance,
                    CHECK,
                    layer,
                    findings,
                ) else {
                    continue;
                };
                let Some(marker) =
                    geometry_result_for_check(target.try_location_f64(), CHECK, &[layer], findings)
                else {
                    continue;
                };
                findings.push(Violation::new(
                    CHECK,
                    Severity::Warning,
                    vec![layer.into()],
                    None,
                    Vec::new(),
                    vec![marker],
                    Some(format!(
                        "likely fiducial is {:#.6} from board edge, below clearance {:#.6}",
                        gap.diagnostic_decimal(-256),
                        edge_clearance.diagnostic_decimal(-256)
                    )),
                ));
            }
        }
        log::trace!(
            "fiducial readiness: source={} layers={target_layers} edge_candidates={edges} rect_rejections={rejected} exact_edge_checks={measured} edge_clearance={:#.6} violations={}",
            board.source,
            edge_clearance.diagnostic_decimal(-256),
            findings.len()
        );
        Ok(())
    })
}
