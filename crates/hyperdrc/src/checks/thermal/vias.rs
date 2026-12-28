//! Count and measure same-net via fields for individual power zones.

use super::{looks_high_current_net, record, review, selected_copper_features};
use crate::Scalar;
use crate::checks::spatial::NativeRegionSpatialIndex;
use crate::checks::spread::maximum_point_spread;
use crate::checks::{intersection_for_check, required_geometry_for_check};
use crate::kicad::{BoardModel, CopperFeature, CopperKind};
use crate::report::{Severity, Violation};

/// Warn for each likely high-current zone with fewer than `minimum_vias`
/// same-net via records on that layer. Count each record once, including
/// coincident records. An interior anchor, regularized overlap or boundary
/// distance within `anchor_tolerance` suffices. An empty layer list selects
/// all layers. An undecidable membership or report marker stays uncertain.
pub fn thermal_via_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    minimum_vias: usize,
    anchor_tolerance: &Scalar,
) -> Vec<Violation> {
    review_zones(board, selected_layers, minimum_vias, anchor_tolerance, None)
}

/// Use the same via membership as [thermal_via_readiness]. With at least
/// `minimum_vias` records, warn if the greatest native center distance
/// is strictly below `minimum_spread`. Disable this screen for counts
/// below two or nonpositive limits. A warning retains all matched anchors
/// in source order. An unavailable decision or required marker affects
/// only its zone unless the shared solver budget is exhausted.
pub fn thermal_via_distribution_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    minimum_vias: usize,
    minimum_spread: &Scalar,
    anchor_tolerance: &Scalar,
) -> Vec<Violation> {
    review_zones(
        board,
        selected_layers,
        minimum_vias,
        anchor_tolerance,
        Some(minimum_spread),
    )
}

/// Share layer selection, anchor and region indexing, and per-zone
/// attribution. A supplied spread limit selects distribution review.
fn review_zones(
    board: &BoardModel,
    layers: &[String],
    minimum_vias: usize,
    tolerance: &Scalar,
    minimum_spread: Option<&Scalar>,
) -> Vec<Violation> {
    let check = if minimum_spread.is_some() {
        "thermal-via-distribution-readiness"
    } else {
        "thermal-via-readiness"
    };
    review(board, check, |findings| {
        if let Some(limit) = minimum_spread
            && (minimum_vias < 2 || crate::scalar::try_compare(limit, &Scalar::zero())?.is_le())
        {
            return Ok(());
        }
        let features = selected_copper_features(board, layers);
        let vias: Vec<_> = features
            .iter()
            .copied()
            .filter(|f| f.kind == CopperKind::Via)
            .collect();
        let index = NativeRegionSpatialIndex::including_anchors(&vias, tolerance)?;
        let mut candidates = 0;
        for zone in features.into_iter().filter(|f| f.kind == CopperKind::Zone) {
            let Some(net) = zone.net.as_deref().filter(|n| looks_high_current_net(n)) else {
                continue;
            };
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            let nearby = index.candidates_near_by_axis(&zone.region, tolerance)?;
            candidates += nearby.len();
            let Some(matched) = record(
                findings,
                zone_vias(nearby.into_iter().map(|i| vias[i]), zone, tolerance, check),
            ) else {
                continue;
            };
            let result = zone_finding(zone, net, &matched, minimum_vias, minimum_spread, check);
            if let Some(Some(warning)) =
                crate::checks::geometry_result_for_check(result, check, &[&zone.layer], findings)
            {
                findings.push(warning);
            }
        }
        log::trace!(
            "{check} source={} vias={} via_buckets={} candidate_vias={candidates} minimum_vias={minimum_vias} violations={}",
            board.source,
            vias.len(),
            index.bucket_count(),
            findings.len()
        );
        Ok(())
    })
}

/// Test only selected same-layer and same-net records. A source failure
/// must not turn into a smaller via set. Stop testing a record as soon
/// as an interior anchor or overlap supplies the required evidence.
fn zone_vias<'a>(
    candidates: impl Iterator<Item = &'a CopperFeature>,
    zone: &CopperFeature,
    tolerance: &Scalar,
    check: &str,
) -> Result<Vec<&'a CopperFeature>, Box<Violation>> {
    let layer = || vec![zone.layer.clone()];
    required_geometry_for_check(zone.region.ensure_exact_geometry(check), check, layer())?;
    let mut matched = Vec::new();
    for via in candidates.filter(|via| via.layer == zone.layer && via.net == zone.net) {
        required_geometry_for_check(via.region.ensure_exact_geometry(check), check, layer())?;
        let inside = required_geometry_for_check(
            zone.region
                .classify_xy(via.location[0].clone(), via.location[1].clone()),
            check,
            layer(),
        )? == hypercurve::RegionPointLocation::Inside;
        if !inside {
            let overlap = intersection_for_check(&via.region, &zone.region, check, layer())?;
            if crate::checks::is_empty_for_check(&overlap, check, layer())?
                && !required_geometry_for_check(
                    crate::checks::distance::region_boundaries_within(
                        &via.region,
                        &zone.region,
                        tolerance,
                    ),
                    check,
                    layer(),
                )?
            {
                continue;
            }
        }
        matched.push(via);
    }
    Ok(matched)
}

/// Count all matching records before computing a diameter. Require
/// finite locations only after proving a shortfall.
fn zone_finding(
    zone: &CopperFeature,
    net: &str,
    vias: &[&CopperFeature],
    minimum_vias: usize,
    minimum_spread: Option<&Scalar>,
    check: &str,
) -> Result<Option<Violation>, crate::PcbGeometryUncertainty> {
    let via_count = vias.len();
    let (locations, message) = if let Some(limit) = minimum_spread {
        if via_count < minimum_vias {
            return Ok(None);
        }
        let spread = maximum_point_spread(vias.iter().map(|via| &via.location))?;
        log::trace!(
            "{check} zone_net={net} vias={via_count} hull_points={} caliper_steps={} spread={:.6}",
            spread.hull_points,
            spread.caliper_steps,
            spread.distance
        );
        if crate::scalar::try_compare(&spread.distance, limit)?.is_ge() {
            return Ok(None);
        }
        (
            vias.iter()
                .map(|via| via.try_location_f64())
                .collect::<Result<Vec<_>, _>>()?,
            format!(
                "likely power or thermal zone {net} has {via_count} parsed same-net vias but via-field spread {:.6} is below {limit:.6}; review thermal via distribution and heat spreading",
                spread.distance
            ),
        )
    } else {
        if via_count >= minimum_vias {
            return Ok(None);
        }
        (
            vec![zone.try_location_f64()?],
            format!(
                "likely power or thermal zone {net} has {via_count} parsed same-net via(s), below review threshold {minimum_vias}"
            ),
        )
    };
    Ok(Some(Violation::new(
        check,
        Severity::Warning,
        vec![zone.layer.clone()],
        None,
        Vec::new(),
        locations,
        Some(message),
    )))
}
