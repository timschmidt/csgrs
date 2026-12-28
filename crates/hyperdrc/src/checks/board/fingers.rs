//! Screen selected copper on possible card-edge contact nets.
//!
//! An empty layer list includes all layers. The ASCII substrings GOLD,
//! FINGER and EDGE match anywhere regardless of case. Confirm the net
//! names, finish and bevel intent against the fabrication drawing.
//! Independent failures produce geometry uncertainty in source order.
//! Exhausting shared work invalidates the entire review.

use super::{looks_gold_finger_net, selected_copper_features};
use crate::Scalar;
use crate::checks::drill::drill_radius_with_clearance;
use crate::checks::spatial::NativeRegionSpatialIndex;
use crate::checks::{
    boundary_distance_for_check, geometry_result_for_check, metric_cmp_for_check,
    point_boundary_within_for_check, review_board,
};
use crate::kicad::{BoardModel, CopperFeature, CopperKind, DrillFeature};
use crate::report::{Severity, Violation};

/// Attach the source anchor only after the contact qualifies. Attribute
/// an unrepresentable marker to its own layer and keep adjacent findings.
fn warn_contact(
    feature: &CopperFeature,
    check: &str,
    message: String,
    findings: &mut Vec<Violation>,
) {
    if let Some(anchor) = geometry_result_for_check(
        feature.try_location_f64(),
        check,
        &[&feature.layer],
        findings,
    ) {
        findings.push(Violation::new(
            check,
            Severity::Warning,
            vec![feature.layer.clone()],
            None,
            Vec::new(),
            vec![anchor],
            Some(message),
        ));
    }
}

/// Warn for each via feature on a likely card-edge net, even far from
/// the edge. An empty layer selection includes every layer. The name
/// alone suggests plating intent. A failed report marker blocks its
/// warning, while shared work exhaustion blocks the complete review.
pub fn gold_finger_readiness(board: &BoardModel, selected_layers: &[String]) -> Vec<Violation> {
    /// Attribute both the warning and any failed check to the same rule.
    const CHECK: &str = "gold-finger-readiness";
    review_board(board, CHECK, |findings| {
        let features = selected_copper_features(board, selected_layers);
        let mut finger_features = 0usize;
        let mut finger_vias = 0usize;

        for feature in &features {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            let Some(net) = feature.net.as_deref() else {
                continue;
            };
            if !looks_gold_finger_net(net) {
                continue;
            }
            finger_features += 1;
            if feature.kind != CopperKind::Via {
                continue;
            }
            finger_vias += 1;

            warn_contact(
                feature,
                CHECK,
                format!(
                    "likely gold-finger net {net} has via copper; review no-via finger plating and bevel keepout rules"
                ),
                findings,
            );
        }

        log::trace!(
            "gold-finger readiness: source={} selected_features={} finger_features={} finger_vias={} selected_layers={} violations={}",
            board.source,
            features.len(),
            finger_features,
            finger_vias,
            selected_layers.len(),
            findings.len()
        );

        Ok(())
    })
}

/// Warn for each likely finger pad or segment whose minimum native
/// boundary gap to the outline strictly exceeds `edge_distance` in mm.
/// An empty layer selection includes every layer. A missing outline or
/// empty boundary supplies no gap. The gap alone cannot establish which
/// side of the outline the copper occupies. A failed measure, comparison
/// or marker blocks that feature. Shared exhaustion blocks the review.
pub fn gold_finger_edge_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    edge_distance: &Scalar,
) -> Vec<Violation> {
    /// Attribute both the warning and any failed check to the same rule.
    const CHECK: &str = "gold-finger-edge-readiness";
    review_board(board, CHECK, |findings| {
        let Some(outline) = &board.board_outline else {
            log::trace!(
                "gold-finger edge readiness: source={} selected_layers={} has_outline=false edge_distance={edge_distance:.6} violations=0",
                board.source,
                selected_layers.len()
            );
            return Ok(());
        };

        let features = selected_copper_features(board, selected_layers);
        let mut finger_features = 0usize;
        let mut measured_features = 0usize;

        for feature in &features {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            let Some(net) = feature.net.as_deref() else {
                continue;
            };
            if !looks_gold_finger_net(net)
                || !matches!(feature.kind, CopperKind::Pad | CopperKind::Segment)
            {
                continue;
            }
            finger_features += 1;
            let Some(gap) = boundary_distance_for_check(
                &feature.region,
                outline,
                CHECK,
                &[&feature.layer],
                findings,
            ) else {
                continue;
            };
            measured_features += 1;
            if metric_cmp_for_check(&gap, edge_distance, CHECK, &[&feature.layer], findings)
                .is_none_or(|order| !order.is_gt())
            {
                continue;
            }

            warn_contact(
                feature,
                CHECK,
                format!(
                    "likely gold-finger net {net} is {gap:.6} from board edge, beyond expected edge-finger band {edge_distance:.6}; review card-edge placement and bevel intent"
                ),
                findings,
            );
        }

        log::trace!(
            "gold-finger edge readiness: source={} selected_features={} finger_features={} measured_features={} selected_layers={} has_outline=true edge_distance={edge_distance:.6} violations={}",
            board.source,
            features.len(),
            finger_features,
            measured_features,
            selected_layers.len(),
            findings.len()
        );

        Ok(())
    })
}

/// Review board drills followed by supplied drills against all kinds of
/// likely finger copper on selected layers (all layers for an empty list).
/// A center inside or on copper qualifies, as does a boundary gap at most
/// the drill radius plus `keepout` in mm. Contact counts without area, so
/// `min_area` is unused. A negative combined radius or a failed predicate
/// or marker produces uncertainty. Independent pairs continue unless the
/// shared work budget runs out, which rejects the whole review.
pub fn gold_finger_drill_keepout_readiness(
    board: &BoardModel,
    extra_drills: &[DrillFeature],
    selected_layers: &[String],
    keepout: &Scalar,
    _min_area: &Scalar,
) -> Vec<Violation> {
    /// Attribute both the warning and any failed check to the same rule.
    const CHECK: &str = "gold-finger-drill-keepout-readiness";
    review_board(board, CHECK, |findings| {
        let fingers = selected_copper_features(board, selected_layers)
            .into_iter()
            .filter(|f| f.net.as_deref().is_some_and(looks_gold_finger_net))
            .collect::<Vec<_>>();
        if fingers.is_empty() {
            return Ok(());
        }
        let index = NativeRegionSpatialIndex::new(fingers.iter().map(|f| &f.region), keepout)?;
        let mut exact_pairs = 0_usize;
        for drill in board.drills.iter().chain(extra_drills) {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            let Some(radius) = geometry_result_for_check(
                drill_radius_with_clearance(drill, keepout),
                CHECK,
                &[&board.source],
                findings,
            ) else {
                continue;
            };
            for i in index.candidates_near_point(&drill.location, &radius)? {
                if hypersolve::work_budget::exhaustion().is_some() {
                    break;
                }
                let finger = fingers[i];
                exact_pairs += 1;
                let [x, y] = &drill.location;
                let layers = [finger.layer.as_str()];
                let Some(location) = geometry_result_for_check(
                    finger.region.classify_xy(x.clone(), y.clone()),
                    CHECK,
                    &layers,
                    findings,
                ) else {
                    continue;
                };
                if location == hypercurve::RegionPointLocation::Outside
                    && point_boundary_within_for_check(
                        &drill.location,
                        &finger.region,
                        &radius,
                        CHECK,
                        &layers,
                        findings,
                    ) != Some(true)
                {
                    continue;
                }
                let markers = drill.try_location_f64().and_then(|center| {
                    finger.try_location_f64().map(|anchor| vec![center, anchor])
                });
                let Some(markers) = geometry_result_for_check(markers, CHECK, &layers, findings)
                else {
                    continue;
                };
                findings.push(Violation::new(
                CHECK, Severity::Warning, vec![finger.layer.clone()], None,
                Vec::new(), markers,
                Some(format!(
                    "likely gold-finger copper {:?} intersects drill/mechanical keepout {keepout:.6}; review no-drill finger plating and bevel keepout",
                    finger.net
                )),
            ));
            }
        }
        log::trace!(
            "gold-finger drill keepout readiness: source={} fingers={} drills={} spatial_buckets={} exact_pairs={exact_pairs} keepout={keepout:.6} violations={}",
            board.source,
            fingers.len(),
            board.drills.len() + extra_drills.len(),
            index.bucket_count(),
            findings.len()
        );
        Ok(())
    })
}
