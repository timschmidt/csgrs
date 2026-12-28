//! Native authored-center proximity for RF ground-via fences.

use crate::Scalar;
use crate::checks::board::{looks_ground_net, looks_rf_or_antenna_net, selected_copper_features};
use crate::checks::{measurements, spatial::NativePointSpatialIndex};
use crate::kicad::{BoardModel, CopperKind};
use crate::report::{Severity, Violation};

/// Review non-via RF/antenna features for nearby same-layer ground via centers.
/// Native enclosures only schedule candidates; checked closed-radius predicates
/// decide matches. An unresolved candidate remains uncertainty unless another
/// candidate proves the required match. Empty selection includes all layers.
/// Each missing fence needs a finite RF marker. A failed query affects that
/// feature alone unless shared work is denied. Via pitch and continuity are
/// outside this placement review.
pub fn rf_via_fence_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    fence_distance: &Scalar,
) -> Vec<Violation> {
    /// Name the RF ground via search in uncertainty reports when a nearby
    /// same-layer center cannot be confirmed or ruled out.
    const CHECK: &str = "rf-via-fence-readiness";
    crate::checks::review_board(board, CHECK, |violations| {
        let features = selected_copper_features(board, selected_layers);
        let ground_vias = features
            .iter()
            .copied()
            .filter(|feature| {
                feature.kind == CopperKind::Via
                    && feature.net.as_deref().is_some_and(looks_ground_net)
            })
            .collect::<Vec<_>>();
        let index = NativePointSpatialIndex::new(
            ground_vias.iter().map(|feature| &feature.location),
            fence_distance,
        )?;

        let mut rf_feature_count = 0;
        let mut candidate_count = 0;
        let mut exact_distance_count = 0;
        for feature in features {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            let Some(net) = feature
                .net
                .as_deref()
                .filter(|net| looks_rf_or_antenna_net(net))
            else {
                continue;
            };
            if feature.kind == CopperKind::Via {
                continue;
            }
            rf_feature_count += 1;
            let candidates = index
                .candidates_near(&feature.location)?
                .into_iter()
                .filter(|&other| ground_vias[other].layer == feature.layer)
                .collect::<Vec<_>>();
            candidate_count += candidates.len();
            crate::checks::review_finding(board, CHECK, violations, || {
                let has_fence = measurements::any_match(candidates, |other| {
                    exact_distance_count += 1;
                    measurements::points_within_radius(
                        &feature.location,
                        &ground_vias[other].location,
                        fence_distance,
                    )
                })?;
                if has_fence {
                    return Ok(None);
                }
                let message = format!(
                    "likely RF or antenna net {net} has no parsed same-layer ground via within {:.6}; review via fence, coplanar ground, and launch shielding intent",
                    fence_distance
                );
                Ok(Some(Violation::new(
                    "rf-via-fence-readiness",
                    Severity::Warning,
                    vec![feature.layer.clone()],
                    None,
                    Vec::new(),
                    vec![measurements::report_point(&feature.location)?],
                    Some(message),
                )))
            });
        }
        log::trace!(
            "RF via-fence readiness: source={} features={} ground_vias={} buckets={} candidate_ground_vias={} exact_distance_checks={} fence_distance={:#.6} violations={}",
            board.source,
            rf_feature_count,
            ground_vias.len(),
            index.bucket_count(),
            candidate_count,
            exact_distance_count,
            fence_distance.diagnostic_decimal(-256),
            violations.len(),
        );
        debug_assert!(exact_distance_count <= candidate_count);
        Ok(())
    })
}
