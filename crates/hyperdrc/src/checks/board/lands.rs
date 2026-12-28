//! Same-net checks for vias on pads and narrow tracks entering copper lands.
//!
//! Geometry determines contact independently of the authored feature anchors.
//! An unavailable enclosure keeps the pair eligible for exact intersection.
//! Dense or unbounded searches can still visit every source and land pair.

use super::{component_shapes_above, narrow_copper_width, selected_copper_features};
use crate::checks::spatial::NativeRegionSpatialIndex;
use crate::checks::{
    geometry_result_for_check, intersection_for_check, record_result, review_board,
};
use crate::kicad::{BoardModel, CopperFeature, CopperKind};
use crate::report::{Severity, Violation};
use crate::{PcbGeometryUncertainty, PcbRegion, Scalar};

/// Warn for each via and pad with the same assigned net and selected
/// layer whose copper overlap has a connected component strictly above
/// `min_area` in square millimeters. An empty selection admits all layers.
/// A shared edge or point supplies no material. This screen does not
/// establish drill containment, filling, tenting or paste treatment.
///
/// Each warning needs the qualifying polygons and finite via and pad
/// markers in that order. A failed intersection, area decision or required
/// projection blocks that pair. Other pairs remain eligible. Shared work
/// exhaustion blocks the whole board review.
pub fn via_in_pad_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    min_area: &Scalar,
) -> Vec<Violation> {
    review_lands(board, selected_layers, min_area, LandRule::ViaInPad)
}

/// Warn for narrow segments overlapping a pad or via on the same
/// assigned net and selected layer. An empty selection admits all layers.
/// The shorter axis-aligned segment span must be positive and strictly
/// below `min_neck_width` in millimeters. This screen can miss a rotated
/// or locally narrow entry and does not establish reinforcement.
///
/// A warning needs both feature markers, segment first, and at least one
/// connected overlap component strictly above `min_area` in square
/// millimeters. Include all qualifying components. A failed width query
/// blocks that segment. A failed intersection, area decision or required
/// projection blocks that pair. Shared work exhaustion blocks the board.
pub fn teardrop_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    min_neck_width: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    review_lands(
        board,
        selected_layers,
        min_area,
        LandRule::Teardrop(min_neck_width),
    )
}

/// Select the source role and any measurement required before intersection.
enum LandRule<'a> {
    /// Compare via copper with footprint pads without a width gate.
    ViaInPad,
    /// Compare narrow segment copper with pads and via lands.
    Teardrop(
        /// Exclusive upper limit on the shorter segment span in millimeters.
        &'a Scalar,
    ),
}

/// Search in board order and measure a segment once, only after a
/// same-layer, same-net candidate survives the outward axis filter.
fn review_lands(
    board: &BoardModel,
    selected_layers: &[String],
    min_area: &Scalar,
    rule: LandRule<'_>,
) -> Vec<Violation> {
    let (check, kind) = match rule {
        LandRule::ViaInPad => ("via-in-pad-readiness", CopperKind::Via),
        LandRule::Teardrop(_) => ("teardrop-readiness", CopperKind::Segment),
    };
    review_board(board, check, |findings| {
        let features = selected_copper_features(board, selected_layers);
        let lands = features
            .iter()
            .copied()
            .filter(|f| {
                f.kind == CopperKind::Pad
                    || (kind == CopperKind::Segment && f.kind == CopperKind::Via)
            })
            .collect::<Vec<_>>();
        let zero = Scalar::zero();
        let index = NativeRegionSpatialIndex::new(lands.iter().map(|land| &land.region), &zero)?;
        let mut measured = 0;
        let mut pairs = 0;
        for source in features
            .into_iter()
            .filter(|f| f.kind == kind && f.net.is_some())
        {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            let mut candidates = index
                .candidates_near_by_axis(&source.region, &zero)?
                .into_iter()
                .map(|i| lands[i])
                .filter(|land| source.layer == land.layer && source.net == land.net)
                .peekable();
            if candidates.peek().is_none() {
                continue;
            }
            let layers = [source.layer.as_str()];
            let width = match rule {
                LandRule::ViaInPad => None,
                LandRule::Teardrop(limit) => {
                    let Some(Some(width)) = geometry_result_for_check(
                        narrow_copper_width(source, limit, &mut measured),
                        check,
                        &layers,
                        findings,
                    ) else {
                        continue;
                    };
                    Some((width, limit))
                }
            };
            for land in candidates {
                if hypersolve::work_budget::exhaustion().is_some() {
                    break;
                }
                pairs += 1;
                let Some(overlap) = record_result(
                    findings,
                    intersection_for_check(
                        &source.region,
                        &land.region,
                        check,
                        vec![source.layer.clone()],
                    ),
                ) else {
                    continue;
                };
                let report = land_warning(check, source, land, &overlap, min_area, width.as_ref());
                if let Some(Some(warning)) =
                    geometry_result_for_check(report, check, &layers, findings)
                {
                    findings.push(warning);
                }
            }
        }
        log::trace!(
            "{check}: source={} lands={} buckets={} measured_segments={measured} exact_pairs={pairs} min_area={:#.9} violations={}",
            board.source,
            lands.len(),
            index.bucket_count(),
            min_area.diagnostic_decimal(-256),
            findings.len()
        );
        Ok(())
    })
}

/// Publish the complete overlap evidence or its failure. Request both
/// markers only after at least one component qualifies. A measured width
/// and its limit identify the segment case.
fn land_warning(
    check: &str,
    source: &CopperFeature,
    land: &CopperFeature,
    overlap: &PcbRegion,
    min_area: &Scalar,
    width: Option<&(Scalar, &Scalar)>,
) -> Result<Option<Violation>, PcbGeometryUncertainty> {
    let shapes =
        component_shapes_above(overlap.exact_component_regions()?, &source.layer, min_area)?;
    if shapes.is_empty() {
        return Ok(None);
    }
    let locations = vec![source.try_location_f64()?, land.try_location_f64()?];
    let message = match width {
        Some((width, limit)) => format!(
            "same-net segment neck width {width:.6} into {:?} is below {limit:.6}; consider teardrops or wider entry geometry",
            land.kind
        ),
        None => "via copper overlaps a same-net pad; confirm via-in-pad fill, tenting, or paste treatment".to_owned(),
    };
    Ok(Some(Violation::new(
        check,
        Severity::Warning,
        vec![source.layer.clone()],
        None,
        shapes,
        locations,
        Some(message),
    )))
}
