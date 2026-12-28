//! Same-layer material connectivity and local anchor evidence.

use super::{copper_contact, selected_copper_features};
use crate::checks::copper_pairs::{GuardCounts, NearbyCopper};
use crate::checks::differential::differential_pair_key;
use crate::checks::measurements::{any_match, bounds_center, report_point};
use crate::checks::spatial::NativeRegionSpatialIndex;
use crate::checks::{geometry_result_for_check, record_result, review_board, review_finding};
use crate::constraint_policy::DifferentialRole as DifferentialSide;
use crate::kicad::{BoardModel, CopperFeature, CopperKind};
use crate::report::{Severity, Violation};
use crate::{PcbGeometryUncertainty, PcbRegion, Scalar};
use std::collections::BTreeMap;

/// One vertex of the copper contact graph. Regularization separates
/// disjoint islands inside a source while preserving the holes of each.
enum Piece<'a> {
    /// A single material component retains its authored feature anchor.
    Whole(
        /// Borrow both copper geometry and the original marker without cloning.
        &'a CopperFeature,
    ),
    /// A multi-component feature supplies one native region per piece.
    Split(
        /// Isolate the larger region owner so ordinary vertices stay compact.
        Box<PcbRegion>,
    ),
}

impl Piece<'_> {
    /// Borrow the filled set used for both candidate scheduling and exact contact.
    fn region(&self) -> &PcbRegion {
        match self {
            Self::Whole(f) => &f.region,
            Self::Split(r) => r,
        }
    }

    /// Project only when a finding needs a marker. A split component uses
    /// its box center, which may be outside the material or coincide with
    /// another marker. The center never participates in the graph.
    fn marker(&self) -> Result<[f64; 2], PcbGeometryUncertainty> {
        match self {
            Self::Whole(f) => f.try_location_f64(),
            Self::Split(region) => {
                let bounds = region.try_native_bounds()?.ok_or_else(|| {
                    crate::operations::failure(
                        "copper-component-marker",
                        None,
                        "missing material bounds",
                    )
                })?;
                report_point(&bounds_center(&bounds))
            }
        }
    }
}

/// Validate each owner, omit empty material and keep all component identities.
/// One failed decomposition prevents a complete count for this net and layer.
fn pieces<'a>(
    features: impl IntoIterator<Item = &'a CopperFeature>,
) -> Result<Vec<Piece<'a>>, PcbGeometryUncertainty> {
    crate::operations::evaluate("copper-pieces", None, || {
        let mut result = Vec::new();
        for feature in features {
            // One regularized filled-left loop bounds one material piece.
            // Multiple loops require the kernel's hole and component ownership.
            match feature.region.regularized_geometry("copper-pieces")?.len() {
                0 => {}
                1 => result.push(Piece::Whole(feature)),
                _ => match feature.region.exact_component_regions()? {
                    [_] => result.push(Piece::Whole(feature)),
                    components => result.extend(components.iter().map(|region| {
                        Piece::Split(Box::new(PcbRegion::new_shared(
                            region.clone(),
                            feature.region.metadata().clone(),
                        )))
                    })),
                },
            }
        }
        Ok(result)
    })
}

/// Find the first piece of each connected component in source order.
/// While growing a component, keep at most one failed edge per unreached
/// vertex. A later proved path to that vertex makes the failed edge internal.
/// At the end of the walk, any remaining failure crosses the cut and blocks
/// an exact component count. No adjacency matrix or report geometry is needed.
fn island_roots(
    pieces: &[Piece<'_>],
    layer: &str,
    tolerance: &Scalar,
    check: &str,
) -> Result<Vec<usize>, Box<Violation>> {
    let failure = |error| {
        Box::new(crate::checks::geometry_uncertainty_violation(
            check,
            vec![layer.to_owned()],
            error,
        ))
    };
    let index = NativeRegionSpatialIndex::new(pieces.iter().map(Piece::region), tolerance)
        .map_err(failure)?;
    let mut seen = vec![false; pieces.len()];
    let mut roots = Vec::new();
    let mut pending = BTreeMap::new();
    let mut stack = Vec::new();
    let mut pairs = 0;
    for start in 0..pieces.len() {
        if seen[start] {
            continue;
        }
        roots.push(start);
        seen[start] = true;
        stack.push(start);
        while let Some(i) = stack.pop() {
            let left = pieces[i].region();
            for j in index
                .candidates_near_by_axis(left, tolerance)
                .map_err(failure)?
            {
                if seen[j] {
                    continue;
                }
                pairs += 1;
                match copper_contact(left, pieces[j].region(), layer, tolerance, check) {
                    Ok(true) => {
                        seen[j] = true;
                        pending.remove(&j);
                        stack.push(j);
                    }
                    Ok(false) => {}
                    Err(e) => {
                        if hypersolve::work_budget::exhaustion().is_some() {
                            return Err(e);
                        }
                        pending.entry(j).or_insert(e);
                    }
                }
            }
        }
        if let Some((_, error)) = pending.pop_first() {
            return Err(error);
        }
    }
    log::trace!(
        "{check}: layer={layer} pieces={} spatial_buckets={} exact_pairs={pairs} components={}",
        pieces.len(),
        index.bucket_count(),
        roots.len()
    );
    Ok(roots)
}

/// Group named copper by exact net and layer labels. Empty selection includes
/// every layer. Each nonempty material component is a vertex. Filled overlap
/// or a boundary gap at most `connection_tolerance` connects two vertices.
/// Report disconnected groups in label order, using the first source marker
/// per island or a native box center for split sources. A refused edge across
/// components, failed source or unavailable marker blocks that group only,
/// subject to shared exhaustion. Vias do not join layers in this review.
pub fn same_net_island_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    connection_tolerance: &Scalar,
) -> Vec<Violation> {
    /// Group disconnected copper warnings and failed connectivity queries by
    /// the rule that considers each named net and layer separately.
    const CHECK: &str = "same-net-island-readiness";
    review_board(board, CHECK, |findings| {
        let mut groups = BTreeMap::new();
        for f in selected_copper_features(board, selected_layers) {
            if let Some(net) = f.net.as_deref() {
                groups
                    .entry((net, f.layer.as_str()))
                    .or_insert_with(Vec::new)
                    .push(f);
            }
        }
        for ((net, layer), features) in groups {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            let Some(pieces) =
                geometry_result_for_check(pieces(features), CHECK, &[layer], findings)
            else {
                continue;
            };
            if pieces.len() < 2 {
                continue;
            }
            let Some(roots) = record_result(
                findings,
                island_roots(&pieces, layer, connection_tolerance, CHECK),
            ) else {
                continue;
            };
            if roots.len() < 2 {
                continue;
            }
            review_finding(board, CHECK, findings, || {
                let locations = roots
                    .iter()
                    .map(|&i| pieces[i].marker())
                    .collect::<Result<Vec<_>, _>>()?;
                Ok(Some(Violation::new(
                    CHECK,
                    Severity::Warning,
                    vec![layer.to_owned()],
                    None,
                    Vec::new(),
                    locations,
                    Some(format!(
                        "net {net} appears as {} disconnected copper islands on one selected layer; review routing, zone refill, or intentional no-connect handling",
                        roots.len()
                    )),
                )))
            });
        }
        Ok(())
    })
}

/// Review each named zone component for direct contact with a non-zone
/// feature of the same net and layer, including named artwork. Empty
/// selection includes all layers. Filled overlap or a closed boundary gap
/// within `anchor_tolerance` suffices. A missing anchor needs a finite
/// feature marker or split component box center. Unresolved candidates
/// block an absence claim unless another contact succeeds. Failures remain
/// local to the zone or piece unless shared work is denied.
pub fn orphaned_zone_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    anchor_tolerance: &Scalar,
) -> Vec<Violation> {
    /// Identify unanchored zone components and failures to establish same-net
    /// contact on the same layer.
    const CHECK: &str = "orphaned-zone-readiness";
    review_board(board, CHECK, |findings| {
        let features = selected_copper_features(board, selected_layers);
        let anchors = features
            .iter()
            .copied()
            .filter(|f| f.kind != CopperKind::Zone && f.net.is_some())
            .collect::<Vec<_>>();
        let index =
            NativeRegionSpatialIndex::new(anchors.iter().map(|f| &f.region), anchor_tolerance)?;
        let mut candidates = 0;
        for zone in features.into_iter().filter(|f| f.kind == CopperKind::Zone) {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            let Some(net) = zone.net.as_deref() else {
                continue;
            };
            let Some(parts) =
                geometry_result_for_check(pieces([zone]), CHECK, &[&zone.layer], findings)
            else {
                continue;
            };
            for part in parts {
                let nearby = index.candidates_near_by_axis(part.region(), anchor_tolerance)?;
                candidates += nearby.len();
                let anchored = any_match(nearby, |i| {
                    let f = anchors[i];
                    if f.layer != zone.layer || f.net != zone.net {
                        return Ok(false);
                    }
                    copper_contact(
                        &f.region,
                        part.region(),
                        &zone.layer,
                        anchor_tolerance,
                        CHECK,
                    )
                });
                if record_result(findings, anchored) != Some(false) {
                    continue;
                }
                review_finding(board, CHECK, findings, || {
                    Ok(Some(Violation::new(
                        CHECK,
                        Severity::Warning,
                        vec![zone.layer.clone()],
                        None,
                        Vec::new(),
                        vec![part.marker()?],
                        Some(format!(
                            "copper zone on net {net} has no parsed same-net pad, via, or segment within {anchor_tolerance:.6}; review zone refill and connectivity"
                        )),
                    )))
                });
            }
        }
        log::trace!(
            "{CHECK}: source={} anchors={} anchor_buckets={} candidate_anchors={candidates} violations={}",
            board.source,
            anchors.len(),
            index.bucket_count(),
            findings.len()
        );
        Ok(())
    })
}

/// Review each differential suffix recognized by the board parser for
/// same-layer ground. Neither a matching partner nor a specific feature kind
/// is required. Empty selection includes all layers. A filled intersection
/// or boundary gap at most `guard_distance` suffices. A failed comparison
/// needs another proved match or a blocking finding. Local report failures
/// retain independent results unless the shared budget is exhausted.
/// Proximity alone cannot certify a return path.
pub fn differential_pair_return_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    guard_distance: &Scalar,
) -> Vec<Violation> {
    /// Attribute ground proximity warnings and failed searches to the individual
    /// differential side under review.
    const CHECK: &str = "differential-pair-return-readiness";
    review_board(board, CHECK, |findings| {
        let features = selected_copper_features(board, selected_layers);
        let guards = NearbyCopper::guards(&features, guard_distance)?;
        let mut counts = GuardCounts::default();
        for feature in features {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            let Some(net) = feature.net.as_deref() else {
                continue;
            };
            let Some((pair, side)) = differential_pair_key(net) else {
                continue;
            };
            if record_result(findings, guards.guards_source(feature, CHECK, &mut counts))
                != Some(false)
            {
                continue;
            }
            let side_label = match side {
                DifferentialSide::Positive => "positive",
                DifferentialSide::Negative => "negative",
            };
            review_finding(board, CHECK, findings, || {
                Ok(Some(Violation::new(
                    CHECK,
                    Severity::Warning,
                    vec![feature.layer.clone()],
                    None,
                    Vec::new(),
                    vec![feature.try_location_f64()?],
                    Some(format!(
                        "likely differential pair {pair} {side_label} side on net {net} has no parsed same-layer ground copper within {guard_distance:.6}; review guard, reference, and return-path intent"
                    )),
                )))
            });
        }
        log::trace!(
            "{CHECK}: source={} guards={counts:?} guard_distance={:#.6} violations={}",
            board.source,
            guard_distance.diagnostic_decimal(-256),
            findings.len()
        );
        Ok(())
    })
}
