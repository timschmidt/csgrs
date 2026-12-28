//! Native copper-boundary review after authored-center cluster qualification.

use super::cluster::{dense_cluster_context, select_below};
use super::dense_pad_inputs;
use crate::Scalar;
use crate::checks::distance::region_boundary_distance;
use crate::checks::intersection_shapes;
use crate::checks::spatial::{NativePointSpatialIndex, NativeRegionSpatialIndex};
use crate::checks::{geometry_result_for_check, measurements, review_board, review_finding};
use crate::kicad::BoardModel;
use crate::report::{Severity, Violation};

/// Review native via/pad copper clearance in dense authored-center clusters.
/// A positive pitch limit must admit a pair among at least sixteen pads
/// on a layer. Search all selected via layers within the closed radius of
/// the mean pad anchor. Empty selection includes every layer. Report at
/// most one strict boundary-gap shortfall per via and qualified layer.
/// `min_area` filters displayed overlap components only. Failed queries
/// leave other vias and layers intact. A nonpositive clearance disables review.
/// A shape enclosure schedules candidates independently of authored anchors.
/// Required center and clearance predicates retain uncertainty. A proved bad
/// pair can support a finding when optional nearest-pair ordering is unknown;
/// the diagnostic distinguishes a certified witness from a certified minimum.
pub fn dense_pad_via_spacing_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    pitch_threshold: &Scalar,
    via_search_radius: &Scalar,
    min_via_clearance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    dense_pad_via_spacing_readiness_with_stats(
        board,
        selected_layers,
        pitch_threshold,
        via_search_radius,
        min_via_clearance,
        min_area,
    )
    .0
}

/// Count spatial candidates and submitted predicates across layers.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct DensePadViaSpacingStats {
    /// Via anchors scheduled for a cluster search.
    pub(super) via_candidates: usize,
    /// Submitted radius tests, including failed comparisons.
    pub(super) exact_via_distances: usize,
    /// Pad envelopes retained for eligible vias.
    pub(super) pad_candidates: usize,
    /// Boundary distance queries, including refused and empty results.
    pub(super) exact_pad_clearances: usize,
}

/// Run the public check with counters for candidate pruning tests. Counts
/// describe attempted work even if a shared denial rejects the report.
pub(super) fn dense_pad_via_spacing_readiness_with_stats(
    board: &BoardModel,
    selected_layers: &[String],
    pitch_threshold: &Scalar,
    via_search_radius: &Scalar,
    min_via_clearance: &Scalar,
    min_area: &Scalar,
) -> (Vec<Violation>, DensePadViaSpacingStats) {
    let mut stats = DensePadViaSpacingStats::default();
    /// Identify boundary clearance findings for vias near a dense pad center,
    /// including failures while building the warning geometry.
    const CHECK: &str = "dense-pad-via-spacing-readiness";
    let findings = review_board(board, CHECK, |violations| {
        if crate::scalar::compare(min_via_clearance, &Scalar::zero())
            .is_some_and(|order| order.is_le())
        {
            return Ok(());
        }
        let (pads_by_layer, vias) = dense_pad_inputs(board, selected_layers);
        let via_index =
            NativePointSpatialIndex::new(vias.iter().map(|via| &via.location), via_search_radius)?;

        let mut pad_buckets = 0;
        for (layer, pads) in pads_by_layer {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            let Some(cluster) = geometry_result_for_check(
                dense_cluster_context(&pads, pitch_threshold),
                CHECK,
                &[&board.source],
                violations,
            )
            .flatten() else {
                continue;
            };
            let pad_index = NativeRegionSpatialIndex::new(
                pads.iter().map(|pad| &pad.region),
                min_via_clearance,
            )?;
            pad_buckets += pad_index.bucket_count();
            let candidates = via_index.candidates_near(&cluster.center)?;
            stats.via_candidates += candidates.len();
            for other in candidates {
                if hypersolve::work_budget::exhaustion().is_some() {
                    break;
                }
                review_finding(board, CHECK, violations, || {
                    stats.exact_via_distances += 1;
                    let via = vias[other];
                    if !measurements::points_within_radius(
                        &cluster.center,
                        &via.location,
                        via_search_radius,
                    )? {
                        return Ok(None);
                    }
                    let candidates = pad_index.candidates_near(&via.region, min_via_clearance)?;
                    stats.pad_candidates += candidates.len();
                    let nearest = select_below(
                        candidates.into_iter().map(|index| {
                            stats.exact_pad_clearances += 1;
                            region_boundary_distance(&pads[index].region, &via.region)
                                .map(|value| value.map(|value| (index, value)))
                        }),
                        min_via_clearance,
                        false,
                    )?;
                    let Some(nearest) = nearest else {
                        return Ok(None);
                    };
                    let pad = pads[nearest.item];
                    let keepout = via.region.offset(min_via_clearance.clone())?;
                    let shapes = intersection_shapes(&keepout, &pad.region, min_area)?;
                    Ok(Some(Violation::new(
                        CHECK,
                        Severity::Warning,
                        vec![layer.clone(), via.layer.clone()],
                        None,
                        shapes,
                        vec![
                            measurements::report_point(&pad.location)?,
                            measurements::report_point(&via.location)?,
                            measurements::report_point(&cluster.center)?,
                        ],
                        Some(format!(
                            "dense pad cluster has {}; {} is below {:.6}, review BGA escape spacing, soldermask web, and via fill/cap intent",
                            cluster
                                .pitch
                                .description("minimum pitch", "certified pitch"),
                            nearest.description(
                                "nearest pad/via clearance",
                                "certified pad/via clearance"
                            ),
                            min_via_clearance.fixed_decimal(),
                        )),
                    )))
                });
            }
        }
        log::trace!(
            "dense pad/via spacing readiness: source={} via_candidates={} exact_via_distances={} pad_buckets={} pad_candidates={} exact_pad_clearances={} violations={}",
            board.source,
            stats.via_candidates,
            stats.exact_via_distances,
            pad_buckets,
            stats.pad_candidates,
            stats.exact_pad_clearances,
            violations.len()
        );
        debug_assert!(stats.exact_via_distances <= stats.via_candidates);
        debug_assert!(stats.exact_pad_clearances <= stats.pad_candidates);
        Ok(())
    });
    (findings, stats)
}

/// Review native pad-boundary spacing in dense clusters as a mask-web proxy.
/// Each selected layer needs sixteen pads and a pair within the positive
/// pitch limit. An empty selection includes all layers. Report one pair
/// per layer strictly below the positive web threshold. Failed layers
/// leave other layers intact. Nested interiors need separate review.
/// Actual parsed solder-mask openings remain the preferred manufacturing input.
/// Native shape enclosures never depend on report rings or authored anchors;
/// required failures stay typed, and optional minimum ordering is qualified.
pub fn dense_pad_mask_bridge_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    pitch_threshold: &Scalar,
    min_mask_web: &Scalar,
) -> Vec<Violation> {
    /// Label warnings and uncertainty from using pad copper spacing as a proxy
    /// for the solder-mask web.
    const CHECK: &str = "dense-pad-mask-bridge-readiness";
    review_board(board, CHECK, |violations| {
        if crate::scalar::compare(min_mask_web, &Scalar::zero()).is_some_and(|order| order.is_le())
        {
            return Ok(());
        }
        let (pads_by_layer, _) = dense_pad_inputs(board, selected_layers);

        for (layer, pads) in pads_by_layer {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            review_finding(board, CHECK, violations, || {
                let Some(cluster) = dense_cluster_context(&pads, pitch_threshold)? else {
                    return Ok(None);
                };
                let index = NativeRegionSpatialIndex::new(
                    pads.iter().map(|pad| &pad.region),
                    min_mask_web,
                )?;
                let mut candidate_count = 0;
                let nearest = crate::checks::spatial::with_candidate_pairs(
                    pads.len(),
                    |left| index.later_candidates_near(left, min_mask_web),
                    |pairs| {
                        select_below(
                            pairs.map(|(left, right)| {
                                candidate_count += 1;
                                region_boundary_distance(&pads[left].region, &pads[right].region)
                                    .map(|value| value.map(|value| ((left, right), value)))
                            }),
                            min_mask_web,
                            false,
                        )
                    },
                )?;
                log::trace!(
                    "dense pad mask-bridge readiness: source={} layer={layer} pads={} buckets={} candidate_pairs={candidate_count} qualified={}",
                    board.source,
                    pads.len(),
                    index.bucket_count(),
                    nearest.is_some()
                );
                let Some(nearest) = nearest else {
                    return Ok(None);
                };
                Ok(Some(Violation::new(
                    CHECK,
                    Severity::Warning,
                    vec![layer],
                    None,
                    Vec::new(),
                    vec![
                        measurements::report_point(&pads[nearest.item.0].location)?,
                        measurements::report_point(&pads[nearest.item.1].location)?,
                        measurements::report_point(&cluster.center)?,
                    ],
                    Some(format!(
                        "dense pad cluster has {}; {} is below mask web {:.6}, review BGA solder-mask bridge and NSMD/SMD pad definition",
                        cluster
                            .pitch
                            .description("minimum pitch", "certified pitch"),
                        nearest.description(
                            "nearest pad copper spacing",
                            "certified pad copper spacing"
                        ),
                        min_mask_web.fixed_decimal(),
                    )),
                )))
            });
        }
        Ok(())
    })
}
