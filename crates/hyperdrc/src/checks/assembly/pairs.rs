//! Same-layer boundary gaps and copper-area balance for assembly pads.

use super::{component_pads, looks_connector_net, short_gap};
use crate::checks::{
    distance, geometry_result_for_check, measurements, review_board,
    spatial::NativeRegionSpatialIndex,
};
use crate::kicad::{BoardModel, CopperFeature};
use crate::report::{Severity, Violation};
use crate::{PcbGeometryUncertainty, Scalar};

/// Warn once per same-layer pair of non-fiducial pads whose shorter
/// native box spans meet `minimum_pad_dimension` and whose boundary
/// distance is strictly below `clearance`. Same-net pairs count. An
/// empty selection includes every layer. These copper boundaries do
/// not describe a courtyard or reliably detect nested interiors.
pub fn component_spacing_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    clearance: &Scalar,
    minimum_pad_dimension: &Scalar,
) -> Vec<Violation> {
    Spacing::Component.review(board, selected_layers, clearance, minimum_pad_dimension)
}

/// Screen likely connectors against other non-fiducial pads on the
/// same selected layer. Exactly one pad must have both a connector-like
/// net and a shorter box span at least `minimum_pad_dimension`.
/// Exclude known equal nets. Report strict boundary-gap shortfalls
/// with the connector first. An empty selection includes all layers.
/// Missing evidence remains uncertain. This cannot prove tool access.
pub fn connector_rework_clearance_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    clearance: &Scalar,
    minimum_pad_dimension: &Scalar,
) -> Vec<Violation> {
    Spacing::Connector.review(board, selected_layers, clearance, minimum_pad_dimension)
}

/// Select the two large-pad roles or a single connector and any neighbor.
#[derive(Clone, Copy)]
enum Spacing {
    /// Both pads must reach the minimum dimension.
    Component,
    /// Only connector-like nets need a size decision.
    Connector,
}

impl Spacing {
    /// Determine pad roles before scheduling pairs. A failed classification
    /// cannot turn a possible connector into an ordinary neighboring pad.
    fn review(
        self,
        board: &BoardModel,
        layers: &[String],
        clearance: &Scalar,
        minimum: &Scalar,
    ) -> Vec<Violation> {
        let check = match self {
            Self::Component => "component-spacing-readiness",
            Self::Connector => "connector-rework-clearance-readiness",
        };
        review_board(board, check, |findings| {
            let mut pads = Vec::new();
            let mut connectors = Vec::new();
            for feature in component_pads(board, layers, check, findings) {
                let needs_size = matches!(self, Self::Component)
                    || feature.net.as_deref().is_some_and(looks_connector_net);
                let large = if needs_size {
                    let Some(large) = geometry_result_for_check(
                        spans_meet_limit(feature, minimum, true),
                        check,
                        &[&feature.layer],
                        findings,
                    ) else {
                        continue;
                    };
                    large
                } else {
                    false
                };
                if large || matches!(self, Self::Connector) {
                    pads.push(feature);
                    if matches!(self, Self::Connector) {
                        connectors.push(large);
                    }
                }
            }
            let mut candidates = 0;
            let mut tested = 0;
            review_pairs(&pads, clearance, check, |pairs| {
                for (i, j) in pairs {
                    candidates += 1;
                    if hypersolve::work_budget::exhaustion().is_some() {
                        break;
                    }
                    let (left, right) = match self {
                        Self::Component => (pads[i], pads[j]),
                        Self::Connector => {
                            if connectors[i] == connectors[j] || pads[i].net == pads[j].net {
                                continue;
                            }
                            if connectors[i] {
                                (pads[i], pads[j])
                            } else {
                                (pads[j], pads[i])
                            }
                        }
                    };
                    tested += 1;
                    let Some(gap) = short_gap(
                        &left.region,
                        &right.region,
                        clearance,
                        check,
                        &left.layer,
                        findings,
                    ) else {
                        continue;
                    };
                    let gap = gap.diagnostic_decimal(-256);
                    let limit = clearance.diagnostic_decimal(-256);
                    let message = match self {
                        Self::Component => format!(
                            "large component pad proxies are {gap:#.6} apart, below assembly component spacing {limit:#.6}; review courtyard/body clearance and rework access"
                        ),
                        Self::Connector => format!(
                            "likely connector pad on net {:?} is {gap:#.6} from neighboring pad, below rework clearance {limit:#.6}; review soldering iron and connector rework access",
                            left.net
                        ),
                    };
                    report_pair(left, right, check, message, findings);
                }
            })?;
            log::trace!(
                "{check} source={} pads={} connectors={} candidate_pairs={candidates} exact_pairs={tested} clearance={:#.6} minimum_pad_dimension={:#.6} violations={}",
                board.source,
                pads.len(),
                connectors
                    .iter()
                    .filter(|&&is_connector| is_connector)
                    .count(),
                clearance.diagnostic_decimal(-256),
                minimum.diagnostic_decimal(-256),
                findings.len()
            );
            debug_assert!(tested <= candidates);
            Ok(())
        })
    }
}

/// Review positive-area non-fiducial pads with both native box spans
/// at most `max_pad_dimension`. For each same-layer pair except known
/// equal nets, include boundary gaps up to and including `max_pair_gap`.
/// Warn when larger divided by smaller filled area strictly exceeds
/// `max_area_ratio`. An empty selection includes every layer. Unknown
/// decisions and failed markers preserve other pairs. Proximity alone
/// cannot identify a two-terminal package.
pub fn pad_pair_asymmetry_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    max_pair_gap: &Scalar,
    max_area_ratio: &Scalar,
    max_pad_dimension: &Scalar,
) -> Vec<Violation> {
    /// Identify the area-ratio review of nearby pads and any failure to compare them.
    const CHECK: &str = "pad-pair-asymmetry-readiness";
    review_board(board, CHECK, |findings| {
        let mut pads = Vec::new();
        let mut areas = Vec::new();
        for pad in component_pads(board, selected_layers, CHECK, findings) {
            let eligible = || {
                let area = pad.region.try_area()?;
                let keep = crate::scalar::try_compare(&area, &Scalar::zero())?.is_gt()
                    && spans_meet_limit(pad, max_pad_dimension, false)?;
                Ok(keep.then_some(area))
            };
            if let Some(Some(area)) =
                geometry_result_for_check(eligible(), CHECK, &[&pad.layer], findings)
            {
                pads.push(pad);
                areas.push(area);
            }
        }
        let mut candidates = 0;
        let mut tested = 0;
        review_pairs(&pads, max_pair_gap, CHECK, |pairs| {
            for (i, j) in pairs {
                candidates += 1;
                if hypersolve::work_budget::exhaustion().is_some() {
                    break;
                }
                let (left, right) = (pads[i], pads[j]);
                if left.net.is_some() && left.net == right.net {
                    continue;
                }
                tested += 1;
                let ratio = || {
                    let Some(gap) =
                        distance::region_boundary_distance(&left.region, &right.region)?
                    else {
                        return Ok(None);
                    };
                    if distance::compare_metrics(&gap, max_pair_gap)?.is_gt() {
                        return Ok(None);
                    }
                    let (a, b) = if crate::scalar::try_compare(&areas[i], &areas[j])?.is_ge() {
                        (i, j)
                    } else {
                        (j, i)
                    };
                    let ratio = crate::scalar::try_divide(&areas[a], &areas[b])?;
                    Ok(crate::scalar::try_compare(&ratio, max_area_ratio)?
                        .is_gt()
                        .then_some(ratio))
                };
                let Some(Some(area_ratio)) =
                    geometry_result_for_check(ratio(), CHECK, &[&left.layer], findings)
                else {
                    continue;
                };
                let message = format!(
                    "neighboring small pads have copper area ratio {area_ratio:#.3}, above {max_area_ratio:#.3}; review two-terminal land pattern symmetry and tombstoning risk",
                    area_ratio = area_ratio.diagnostic_decimal(-256),
                    max_area_ratio = max_area_ratio.diagnostic_decimal(-256),
                );
                report_pair(left, right, CHECK, message, findings);
            }
        })?;
        log::trace!(
            "{CHECK} source={} candidate_pairs={candidates} exact_pairs={tested} max_pair_gap={:#.6} max_area_ratio={:#.3} max_pad_dimension={:#.6} violations={}",
            board.source,
            max_pair_gap.diagnostic_decimal(-256),
            max_area_ratio.diagnostic_decimal(-256),
            max_pad_dimension.diagnostic_decimal(-256),
            findings.len()
        );
        debug_assert!(tested <= candidates);
        Ok(())
    })
}

/// Require both native spans to meet the inclusive lower or upper
/// bound without ordering them against each other. Either axis can
/// prove exclusion even if the other is unresolved. Empty pads fail.
fn spans_meet_limit(
    pad: &CopperFeature,
    limit: &Scalar,
    lower: bool,
) -> Result<bool, PcbGeometryUncertainty> {
    let Some(spans) = measurements::axis_spans(&pad.region)? else {
        return Ok(false);
    };
    measurements::any_match(spans, |span| {
        let order = crate::scalar::try_compare(&span, limit)?;
        Ok(if lower { order.is_lt() } else { order.is_gt() })
    })
    .map(|excluded| !excluded)
}

/// Review unordered same-layer pairs in board order.
/// Keep a single candidate list even if all shape boxes overlap.
fn review_pairs(
    pads: &[&CopperFeature],
    limit: &Scalar,
    check: &'static str,
    review: impl FnOnce(&mut dyn Iterator<Item = (usize, usize)>),
) -> Result<(), PcbGeometryUncertainty> {
    let index = NativeRegionSpatialIndex::new(pads.iter().map(|p| &p.region), limit)?;
    log::trace!(
        "{check} pads={} buckets={}",
        pads.len(),
        index.bucket_count()
    );
    crate::checks::spatial::with_candidate_pairs(
        pads.len(),
        |i| index.later_candidates_near(i, limit),
        |pairs| {
            review(&mut pairs.filter(|&(i, j)| pads[i].layer == pads[j].layer));
            Ok(())
        },
    )
}

/// Require both finite markers for a proved warning. A projection
/// failure replaces only this pair and retains its layer attribution.
fn report_pair(
    left: &CopperFeature,
    right: &CopperFeature,
    check: &str,
    message: String,
    findings: &mut Vec<Violation>,
) {
    let markers = || Ok(vec![left.try_location_f64()?, right.try_location_f64()?]);
    if let Some(markers) = geometry_result_for_check(markers(), check, &[&left.layer], findings) {
        findings.push(Violation::new(
            check,
            Severity::Warning,
            vec![left.layer.clone()],
            None,
            Vec::new(),
            markers,
            Some(message),
        ));
    }
}
