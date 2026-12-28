//! Dense fine-pitch pad and BGA readiness checks.
//!
//! Authored native centers qualify dense clusters and nearby registration/escape
//! evidence. Copper boundaries decide pad/via and mask-web clearance. These are
//! placement and fabrication review proxies. Native queries run under STRICT.
//! A shared budget denial rejects the batch. Spatial indexes can retain all
//! pairs on dense inputs or when bounds are unavailable.

use std::collections::{BTreeMap, BTreeSet};

use crate::Scalar;
use crate::checks::{
    board::selected_copper_features, geometry_result_for_check, measurements, review_board,
    review_finding, spatial::NativePointSpatialIndex,
};
use crate::kicad::{BoardModel, CopperFeature, CopperKind};
use crate::report::{Severity, Violation};

mod cluster;
mod spacing;
use cluster::{capped_match_count, dense_cluster_context};
use measurements::likely_fiducial;
#[cfg(test)]
use spacing::dense_pad_via_spacing_readiness_with_stats;
/// Check native via gaps and the mask web proxy for qualified groups.
pub use spacing::{dense_pad_mask_bridge_readiness, dense_pad_via_spacing_readiness};

/// Minimum number of pad records on one layer before checking pitch.
const DENSE_PAD_CLUSTER_MIN_PADS: usize = 16;

/// Require two local registration targets near the mean of the remaining
/// pad anchors on each selected layer. An empty selection includes all layers.
/// A group needs sixteen pads and at least one pair within the positive
/// pitch limit. Both pitch and search include equality. A failed pad role
/// blocks the affected layer because it can change the mean.
/// IPC-7351B local registration is represented by the retained two-fiducial
/// placement proxy. Native dimensions decide fiducial eligibility, native pitch
/// qualifies clusters, and checked center distances count same-layer matches.
/// Unknown candidates cannot become an exact count below the required two.
pub fn local_fiducial_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    pitch_threshold: &Scalar,
    search_radius: &Scalar,
) -> Vec<Violation> {
    /// Identify the two-target search around dense pad centers, including failed
    /// role assignments that prevent computing a center.
    const CHECK: &str = "local-fiducial-readiness";
    review_board(board, CHECK, |violations| {
        let mut fiducials = Vec::new();
        let mut unresolved = BTreeSet::new();
        let mut pads_by_layer: BTreeMap<String, Vec<&CopperFeature>> = BTreeMap::new();
        for feature in selected_copper_features(board, selected_layers) {
            if hypersolve::work_budget::exhaustion().is_some() {
                return Ok(());
            }
            let Some(target) = geometry_result_for_check(
                likely_fiducial(feature),
                CHECK,
                &[&board.source],
                violations,
            ) else {
                unresolved.insert(&feature.layer);
                continue;
            };
            if target {
                fiducials.push(feature);
            } else if feature.kind == CopperKind::Pad {
                pads_by_layer
                    .entry(feature.layer.clone())
                    .or_default()
                    .push(feature);
            }
        }
        let index = NativePointSpatialIndex::new(
            fiducials.iter().map(|feature| &feature.location),
            search_radius,
        )?;

        let mut candidate_count = 0;
        let mut exact_distance_count = 0;
        for (layer, pads) in pads_by_layer {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            if unresolved.contains(&layer) {
                continue;
            }
            review_finding(board, CHECK, violations, || {
                let Some(cluster) = dense_cluster_context(&pads, pitch_threshold)? else {
                    return Ok(None);
                };
                let candidates = index.candidates_near(&cluster.center)?;
                candidate_count += candidates.len();
                let count = capped_match_count(candidates, 2, |other| {
                    let feature = fiducials[other];
                    if feature.layer != layer {
                        return Ok(false);
                    }
                    exact_distance_count += 1;
                    measurements::points_within_radius(
                        &cluster.center,
                        &feature.location,
                        search_radius,
                    )
                })?;
                if count >= 2 {
                    return Ok(None);
                }
                Ok(Some(Violation::new(
                    CHECK,
                    Severity::Warning,
                    vec![layer],
                    None,
                    Vec::new(),
                    vec![measurements::report_point(&cluster.center)?],
                    Some(format!(
                        "dense pad cluster has {} but only {count} likely local fiducial(s) within {:.6}; review local fiducials for fine-pitch assembly",
                        cluster
                            .pitch
                            .description("minimum pitch", "certified pitch"),
                        search_radius.fixed_decimal(),
                    )),
                )))
            });
        }
        log::trace!(
            "local fiducial readiness: source={} fiducials={} buckets={} candidates={} exact_distance_checks={} violations={}",
            board.source,
            fiducials.len(),
            index.bucket_count(),
            candidate_count,
            exact_distance_count,
            violations.len()
        );
        debug_assert!(exact_distance_count <= candidate_count);
        Ok(())
    })
}

/// Warn if no selected via lies within the closed search radius of the
/// mean of all pad anchors on a selected layer. An empty selection includes
/// all layers. A group needs sixteen pads and at least one pair within
/// the positive pitch limit. Independent layers retain their findings.
/// The native center proxy applies across selected copper layers. A certified
/// alternative proves an escape via exists; unresolved candidates cannot prove
/// absence. Required pitch/marker failures retain an uncertainty receipt.
pub fn dense_pad_escape_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    pitch_threshold: &Scalar,
    via_search_radius: &Scalar,
) -> Vec<Violation> {
    /// Label missing nearby escape vias and failures to establish their absence
    /// across the selected layers.
    const CHECK: &str = "dense-pad-escape-readiness";
    review_board(board, CHECK, |violations| {
        let (pads_by_layer, vias) = dense_pad_inputs(board, selected_layers);
        let index =
            NativePointSpatialIndex::new(vias.iter().map(|via| &via.location), via_search_radius)?;

        let mut candidate_count = 0;
        let mut exact_distance_count = 0;
        for (layer, pads) in pads_by_layer {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            review_finding(board, CHECK, violations, || {
                let Some(cluster) = dense_cluster_context(&pads, pitch_threshold)? else {
                    return Ok(None);
                };
                let candidates = index.candidates_near(&cluster.center)?;
                candidate_count += candidates.len();
                let has_via = measurements::any_match(candidates, |other| {
                    exact_distance_count += 1;
                    measurements::points_within_radius(
                        &cluster.center,
                        &vias[other].location,
                        via_search_radius,
                    )
                })?;
                if has_via {
                    return Ok(None);
                }
                Ok(Some(Violation::new(
                    CHECK,
                    Severity::Warning,
                    vec![layer],
                    None,
                    Vec::new(),
                    vec![measurements::report_point(&cluster.center)?],
                    Some(format!(
                        "dense pad cluster has {} with no parsed escape via within {:.6}; review BGA/fine-pitch escape strategy",
                        cluster
                            .pitch
                            .description("minimum pitch", "certified pitch"),
                        via_search_radius.fixed_decimal(),
                    )),
                )))
            });
        }
        log::trace!(
            "dense-pad escape readiness: source={} vias={} buckets={} candidates={} exact_distance_checks={} violations={}",
            board.source,
            vias.len(),
            index.bucket_count(),
            candidate_count,
            exact_distance_count,
            violations.len()
        );
        debug_assert!(exact_distance_count <= candidate_count);
        Ok(())
    })
}

/// Collect pads by layer and vias across every selected layer, preserving
/// input order and duplicates. An empty selection includes all copper.
/// Escape and spacing consider every pad, including possible targets.
fn dense_pad_inputs<'a>(
    board: &'a BoardModel,
    selected_layers: &[String],
) -> (
    BTreeMap<String, Vec<&'a CopperFeature>>,
    Vec<&'a CopperFeature>,
) {
    let mut pads_by_layer: BTreeMap<String, Vec<&CopperFeature>> = BTreeMap::new();
    let mut vias = Vec::new();
    for feature in selected_copper_features(board, selected_layers) {
        match feature.kind {
            CopperKind::Pad => pads_by_layer
                .entry(feature.layer.clone())
                .or_default()
                .push(feature),
            CopperKind::Via => vias.push(feature),
            CopperKind::Segment | CopperKind::Zone | CopperKind::Artwork => {}
        }
    }
    (pads_by_layer, vias)
}

#[cfg(test)]
mod tests;
