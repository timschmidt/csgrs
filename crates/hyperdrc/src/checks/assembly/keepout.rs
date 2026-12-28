//! Native keepouts for registration targets and coating-sensitive features.

use crate::checks::{
    geometry_result_for_check, intersection_for_check, measurements, offset_for_check,
    record_result, review_board, spatial::NativeRegionSpatialIndex,
};
use crate::geometry::multipolygon_to_shapes_scalar;
use crate::kicad::{BoardModel, CopperFeature, CopperKind};
use crate::report::{Severity, Violation};
use crate::{PcbGeometryUncertainty, PcbRegion, PcbRegionExt, Scalar};

/// Offset each likely fiducial by `clearance` and review other same-layer
/// copper except fellow fiducials. Report overlap components strictly above
/// `min_area` or, if none qualify, exact contact of the two boundaries.
/// Review the entire offset region, including any retained target interior.
/// An empty layer list includes every layer. Candidate selection needs no
/// finite anchor. Required marker and geometry failures stay local.
pub fn fiducial_keepout_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    clearance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    Keepout::Optical.review(board, selected_layers, clearance, min_area)
}

/// Review pads near likely fiducials, connector nets and critical test
/// nets. Skip self and known same-net pairs. Either feature can be a
/// source, so two sensitive pads can yield two directional warnings.
/// Require a same-layer overlap component strictly above `min_area`
/// after signed offset by `keepout`. Boundary contact alone does not
/// qualify. An empty layer list selects all copper. Missing evidence
/// blocks the affected review. This proxy cannot prove masking intent.
pub fn conformal_coating_keepout_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    keepout: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    Keepout::Coating.review(board, selected_layers, keepout, min_area)
}

/// Source, neighbor and contact conventions for the two offset reviews.
#[derive(Clone, Copy)]
enum Keepout {
    /// Unnamed targets against non-target copper, including boundary contact.
    Optical,
    /// Coating-sensitive features against other pads, requiring positive overlap.
    Coating,
}

impl Keepout {
    /// Classify each selected record once. A coating neighbor need
    /// only be a pad even if its own source status remains unresolved.
    /// Use native shape boxes and retain every pair on missing bounds.
    fn review(
        self,
        board: &BoardModel,
        layers: &[String],
        distance: &Scalar,
        min_area: &Scalar,
    ) -> Vec<Violation> {
        let check = match self {
            Self::Optical => "fiducial-keepout-readiness",
            Self::Coating => "conformal-coating-keepout-readiness",
        };
        review_board(board, check, |findings| {
            let mut sources = Vec::new();
            let mut neighbors = Vec::new();
            for feature in super::selected_copper_features(board, layers) {
                if hypersolve::work_budget::exhaustion().is_some() {
                    break;
                }
                let target = geometry_result_for_check(
                    measurements::likely_fiducial(feature),
                    check,
                    &[&feature.layer],
                    findings,
                );
                match self {
                    Self::Optical => match target {
                        Some(true) => sources.push(feature),
                        Some(false) => neighbors.push(feature),
                        None => {}
                    },
                    Self::Coating => {
                        if feature.kind == CopperKind::Pad {
                            neighbors.push(feature);
                        }
                        if target == Some(true)
                            || feature.net.as_deref().is_some_and(|net| {
                                super::looks_connector_net(net)
                                    || super::looks_testpoint_required_net(net)
                            })
                        {
                            sources.push(feature);
                        }
                    }
                }
            }
            let index =
                NativeRegionSpatialIndex::new(neighbors.iter().map(|f| &f.region), distance)?;
            let mut candidates = 0;
            let mut tested = 0;
            for &source in &sources {
                if hypersolve::work_budget::exhaustion().is_some() {
                    break;
                }
                let nearby = index.candidates_near_by_axis(&source.region, distance)?;
                candidates += nearby.len();
                let mut selected = nearby
                    .into_iter()
                    .map(|i| neighbors[i])
                    .filter(|&other| {
                        source.layer == other.layer
                            && match self {
                                Self::Optical => true,
                                Self::Coating => {
                                    !std::ptr::eq(source, other)
                                        && (source.net.is_none() || source.net != other.net)
                                }
                            }
                    })
                    .peekable();
                if selected.peek().is_none() {
                    continue;
                }
                let layer = || vec![source.layer.clone()];
                let Some(expanded) = record_result(
                    findings,
                    offset_for_check(&source.region, distance.clone(), check, layer()),
                ) else {
                    continue;
                };
                for other in selected {
                    if hypersolve::work_budget::exhaustion().is_some() {
                        break;
                    }
                    tested += 1;
                    let Some(overlap) = record_result(
                        findings,
                        intersection_for_check(&expanded, &other.region, check, layer()),
                    ) else {
                        continue;
                    };
                    let result =
                        self.finding(source, other, &expanded, &overlap, distance, min_area);
                    if let Some(Some(hit)) =
                        geometry_result_for_check(result, check, &[&source.layer], findings)
                    {
                        findings.push(hit);
                    }
                }
            }
            log::trace!(
                "{check} source={} sources={} neighbors={} buckets={} candidate_pairs={candidates} exact_pairs={tested} {}={:#.6} min_area={:#.9} violations={}",
                board.source,
                sources.len(),
                neighbors.len(),
                index.bucket_count(),
                match self {
                    Self::Optical => "clearance",
                    Self::Coating => "keepout",
                },
                distance.diagnostic_decimal(-256),
                min_area.diagnostic_decimal(-256),
                findings.len()
            );
            debug_assert!(tested <= candidates);
            Ok(())
        })
    }

    /// Filter by exact component area before applying the optical
    /// boundary fallback. Only an established hit requires both markers.
    fn finding(
        self,
        source: &CopperFeature,
        other: &CopperFeature,
        expanded: &PcbRegion,
        overlap: &PcbRegion,
        distance: &Scalar,
        min_area: &Scalar,
    ) -> Result<Option<Violation>, PcbGeometryUncertainty> {
        let shapes = multipolygon_to_shapes_scalar(&overlap.try_to_multipolygon()?, min_area)?;
        if shapes.is_empty()
            && (matches!(self, Self::Coating)
                || !crate::checks::distance::region_boundaries_within(
                    expanded,
                    &other.region,
                    &Scalar::zero(),
                )?)
        {
            return Ok(None);
        }
        let distance = distance.diagnostic_decimal(-256);
        let (check, message) = match self {
            Self::Optical => (
                "fiducial-keepout-readiness",
                format!(
                    "likely fiducial has same-layer copper inside optical keepout {distance:#.6}; review placement-camera contrast, mask opening, and assembly fiducial keepout"
                ),
            ),
            Self::Coating => (
                "conformal-coating-keepout-readiness",
                format!(
                    "likely no-coat feature {:?} has neighboring pad {:?} inside coating keepout {distance:#.6}; review conformal-coating mask, cleanliness, and contact/test access",
                    source.net, other.net
                ),
            ),
        };
        Ok(Some(Violation::new(
            check,
            Severity::Warning,
            vec![source.layer.clone()],
            None,
            shapes,
            vec![source.try_location_f64()?, other.try_location_f64()?],
            Some(message),
        )))
    }
}
