//! Authored-center evidence for power-feature heat spreading.

use super::{looks_thermal_or_power_net, review, selected_copper_features};
use crate::Scalar;
use crate::checks::{measurements, spatial::NativePointSpatialIndex};
use crate::kicad::{BoardModel, CopperKind};
use crate::report::{Severity, Violation};

/// Review likely hot or high-current features for nearby same-net zone centers.
/// This placement proxy cannot measure copper area or prove
/// temperature rise. Layer/net eligibility precedes checked native matching.
/// Unresolved candidates cannot prove absence. A certified alternative proves
/// proximity without requiring report projections or copper-shape geometry.
/// Each failed query retains the board source for readiness receipts
/// while other features can still report layer-specific warnings.
pub fn thermal_copper_area_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    search_radius: &Scalar,
) -> Vec<Violation> {
    /// Label the search for nearby same-net zone centers. The rule name refers
    /// to thermal copper area, but this search measures placement only.
    const CHECK: &str = "thermal-copper-area-readiness";
    review(board, CHECK, |violations| {
        let features = selected_copper_features(board, selected_layers);
        let zones = features
            .iter()
            .copied()
            .filter(|f| f.kind == CopperKind::Zone)
            .filter(|f| f.net.as_deref().is_some_and(looks_thermal_or_power_net))
            .collect::<Vec<_>>();
        let index = NativePointSpatialIndex::new(zones.iter().map(|f| &f.location), search_radius)?;
        let mut candidate_count = 0;
        let mut exact_count = 0;
        for feature in features {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            if feature.kind == CopperKind::Zone {
                continue;
            }
            let Some(net) = feature
                .net
                .as_deref()
                .filter(|net| looks_thermal_or_power_net(net))
            else {
                continue;
            };
            let candidates = index.candidates_near(&feature.location)?;
            candidate_count += candidates.len();
            let nearby = measurements::any_match(candidates, |other| {
                let zone = zones[other];
                if zone.layer != feature.layer || zone.net != feature.net {
                    return Ok(false);
                }
                exact_count += 1;
                measurements::points_within_radius(&feature.location, &zone.location, search_radius)
            });
            if crate::checks::geometry_result_for_check(nearby, CHECK, &[&board.source], violations)
                != Some(false)
            {
                continue;
            }
            let Some(location) = crate::checks::geometry_result_for_check(
                measurements::report_point(&feature.location),
                CHECK,
                &[&board.source],
                violations,
            ) else {
                continue;
            };
            violations.push(Violation::new(
                CHECK,
                Severity::Warning,
                vec![feature.layer.clone()],
                None,
                Vec::new(),
                vec![location],
                Some(format!("likely heat or power feature on net {net:?} has no parsed same-net copper zone within {:.6}; review copper area for heat spreading and current return", search_radius.fixed_decimal())),
            ));
        }
        log::trace!(
            "thermal copper-area readiness: source={} zones={} buckets={} candidates={} exact_checks={} violations={}",
            board.source,
            zones.len(),
            index.bucket_count(),
            candidate_count,
            exact_count,
            violations.len()
        );
        debug_assert!(exact_count <= candidate_count);
        Ok(())
    })
}
