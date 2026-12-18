//! Native IPC fixture coverage, accessibility and copper keepout review.
//! Each check uses STRICT and rejects a shared budget denial. Spatial
//! filters may retain all candidates when bounds are unavailable.

use super::{looks_testpoint_required_net, normalize_net, selected_copper_features};
use crate::Scalar;
use crate::checks::{
    distance::point_region_boundary_within, geometry_result_for_check, measurements, review_board,
    review_finding, spatial::NativeRegionSpatialIndex,
};
use crate::ipc356::Ipc356Point;
use crate::kicad::BoardModel;
use crate::report::{Severity, Violation};
use std::collections::{BTreeMap, BTreeSet};

mod access;
mod probe;
/// Check supplied probe metadata, placement and pair spacing.
pub use access::testpoint_accessibility_readiness;

/// Compare critical KiCad net names against normalized IPC test records.
/// Trim and fold ASCII case for matching. Group missing coverage by
/// original spelling in lexical order. An empty selection includes all
/// copper. A failed marker affects only the net that requires it.
/// Covered nets require no geometric projection. Only the first three authored
/// markers for each missing net are required report evidence. This is net-name
/// coverage, not a geometric assertion that a particular pad is accessible.
pub fn testpoint_coverage_readiness(
    board: &BoardModel,
    points: &[Ipc356Point],
    selected_layers: &[String],
) -> Vec<Violation> {
    /// Label critical nets missing from the IPC-D-356 list and failures to place
    /// their markers. A matching name alone says nothing about probe access.
    const CHECK: &str = "testpoint-coverage-readiness";
    review_board(board, CHECK, |findings| {
        let covered = points
            .iter()
            .map(|point| normalize_net(&point.net))
            .collect::<BTreeSet<_>>();
        let mut missing = BTreeMap::<&str, Vec<&[Scalar; 2]>>::new();
        for feature in selected_copper_features(board, selected_layers) {
            let Some(net) = feature.net.as_deref() else {
                continue;
            };
            if !looks_testpoint_required_net(net) || covered.contains(&normalize_net(net)) {
                continue;
            }
            let markers = missing.entry(net).or_default();
            if markers.len() < 3 {
                markers.push(&feature.location);
            }
        }
        for (net, points) in missing {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            review_finding(board, CHECK, findings, || {
                let markers = points
                    .into_iter()
                    .map(measurements::report_point)
                    .collect::<Result<_, _>>()?;
                Ok(Some(Violation::new(
                    CHECK,
                    Severity::Warning,
                    vec![net.to_owned()],
                    None,
                    Vec::new(),
                    markers,
                    Some(format!(
                        "critical net {net:?} has parsed KiCad copper but no matching IPC-D-356 test record"
                    )),
                )))
            });
        }
        Ok(())
    })
}

/// Review native circular probe envelopes against unrelated selected copper.
/// Candidate scheduling uses native shape enclosures, independently of authored
/// markers. Required classification/distance/marker failures retain uncertainty;
/// unknown comparisons cannot also emit a claimed copper intersection.
/// Count each probe and unrelated nonempty shape once. Include points in
/// the copper or on its boundary and closed boundary gaps within clearance
/// plus half the larger of the supplied and minimum diameters. Missing
/// diameters use the minimum. An empty layer selection includes all layers.
/// This is a distance check. The legacy `_min_area` argument has no effect.
/// A failed pair leaves independently certified findings intact.
pub fn testpoint_copper_clearance_readiness(
    board: &BoardModel,
    points: &[Ipc356Point],
    selected_layers: &[String],
    minimum_diameter: &Scalar,
    clearance: &Scalar,
    _min_area: &Scalar,
) -> Vec<Violation> {
    /// Identify the probe envelope check on unrelated copper, including cases
    /// where the overlap query fails.
    const CHECK: &str = "testpoint-copper-clearance-readiness";
    review_board(board, CHECK, |violations| {
        let copper = selected_copper_features(board, selected_layers);
        let index = NativeRegionSpatialIndex::new(copper.iter().map(|f| &f.region), clearance);

        let mut candidates_count = 0;
        let mut exact_count = 0;
        for point in points {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            let point_net = normalize_net(&point.net);
            let mut candidates = probe::candidate_radii(point, minimum_diameter, clearance)
                .iter()
                .flat_map(|radius| index.candidates_near_point(&point.location, radius))
                .collect::<Vec<_>>();
            candidates.sort_unstable();
            candidates.dedup();
            candidates_count += candidates.len();
            let mut radii = None;
            for other in candidates {
                if hypersolve::work_budget::exhaustion().is_some() {
                    return Ok(());
                }
                let feature = copper[other];
                if feature
                    .net
                    .as_deref()
                    .is_some_and(|net| normalize_net(net) == point_net)
                {
                    continue;
                }
                if geometry_result_for_check(
                    feature.region.try_is_empty(),
                    CHECK,
                    &[&board.source],
                    violations,
                ) != Some(false)
                {
                    continue;
                }
                let radii = match &radii {
                    Some(radii) => radii,
                    None => {
                        let Some(valid) = geometry_result_for_check(
                            probe::radii(point, minimum_diameter),
                            CHECK,
                            &[&board.source],
                            violations,
                        ) else {
                            // The same invalid probe blocks all remaining pairs for this record.
                            break;
                        };
                        radii.insert(valid)
                    }
                };
                exact_count += 1;
                review_finding(board, CHECK, violations, || {
                    let inside = feature
                        .region
                        .classify_xy(point.location[0].clone(), point.location[1].clone())?
                        != hypercurve::RegionPointLocation::Outside;
                    if !inside
                        && !measurements::any_match(radii, |radius| {
                            point_region_boundary_within(
                                &point.location,
                                &feature.region,
                                &(radius + clearance),
                            )
                        })?
                    {
                        return Ok(None);
                    }
                    Ok(Some(Violation::new(
                        CHECK,
                        Severity::Warning,
                        vec![feature.layer.clone(), format!("net:{}", point.net)],
                        None,
                        Vec::new(),
                        vec![
                            measurements::report_point(&point.location)?,
                            measurements::report_point(&feature.location)?,
                        ],
                        Some(format!(
                            "IPC-D-356 testpoint probe keepout {:.6} around net {:?} intersects unrelated KiCad copper {:?}; review fixture short risk and probe clearance",
                            clearance.fixed_decimal(),
                            point.net,
                            feature.net
                        )),
                    )))
                });
            }
        }
        log::trace!(
            "testpoint copper clearance: source={} buckets={} candidates={} exact_checks={} violations={}",
            board.source,
            index.bucket_count(),
            candidates_count,
            exact_count,
            violations.len()
        );
        debug_assert!(exact_count <= candidates_count);
        Ok(())
    })
}
