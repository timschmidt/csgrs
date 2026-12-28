//! Stencil and solder-paste readiness heuristics.
//!
//! Review authored profiles in source order, including repeats, or native
//! material components when no authored decomposition is available. Retain
//! holes and combine overlapping paste before measuring coverage. A failed
//! profile, via or pair leaves independent findings intact. An invalid layer,
//! incomplete enumeration or shared work denial blocks the whole review.
//! Report rings and anchors do not determine native measurements.

use super::board::selected_copper_features;
use super::measurements::{bounds_center, drill_radius, points_within_radius, report_point};
use super::spatial::{NativePointSpatialIndex, NativeRegionSpatialIndex};
use super::{
    combine_regions, geometry_result_for_check, intersection_for_check, record_result,
    review_layers, union_for_check,
};
use crate::geometry::{multipolygon_to_shapes_scalar, regions_to_profile};
use crate::kicad::{BoardModel, CopperFeature, CopperKind, DrillFeature};
use crate::projection::NativeProfile;
use crate::report::{Severity, Violation};
use crate::scalar::{scalar, try_compare, try_divide};
use crate::{LayerMetadata, PcbGeometryUncertainty, PcbRegion, PcbRegionExt, Scalar};

/// Paste sources in input order. A missing finite enclosure retains the
/// aperture for an exact test against each queried island or via.
struct Apertures<'a> {
    /// Label for checked geometry and findings.
    name: &'a str,
    /// Native profiles with optional retained report rings.
    parts: Vec<NativeProfile<'a>>,
    /// Outward enclosures in the same order as `parts`.
    index: NativeRegionSpatialIndex,
    /// Number of scheduled profiles, including repeated queries on different pads.
    candidates: usize,
}

impl<'a> Apertures<'a> {
    /// Validate and index every source without requiring a report projection.
    fn new(name: &'a str, paste: &'a PcbRegion) -> Result<Self, PcbGeometryUncertainty> {
        let parts = paste.native_profiles()?;
        let index = NativeRegionSpatialIndex::from_profiles(&parts, name, &Scalar::zero())?;
        Ok(Self {
            name,
            parts,
            index,
            candidates: 0,
        })
    }

    /// Retain possible contact, including tangency, in source order.
    fn near(&mut self, region: &PcbRegion) -> Result<Vec<usize>, PcbGeometryUncertainty> {
        let candidates = self
            .index
            .candidates_near_by_axis(region, &Scalar::zero())?;
        self.candidates += candidates.len();
        Ok(candidates)
    }

    /// Measure the regularized union of pad intersections. For windowpanes,
    /// first filter overlaps strictly by area and require exactly one physical
    /// opening in the union of the corresponding *unclipped* apertures.
    /// Return no area for a clear windowpane or a recorded local failure.
    fn coverage(
        &mut self,
        island: &PcbRegion,
        copper: &str,
        check: &str,
        window_minimum: Option<&Scalar>,
        findings: &mut Vec<Violation>,
    ) -> Option<Scalar> {
        let layers = [self.name, copper];
        let mut overlaps = Vec::new();
        let mut openings = Vec::new();
        for i in geometry_result_for_check(self.near(island), check, &layers, findings)? {
            let aperture = self.parts[i].region(self.name);
            let overlap = record_result(
                findings,
                intersection_for_check(
                    island,
                    &aperture,
                    check,
                    vec![self.name.into(), copper.into()],
                ),
            )?;
            if let Some(minimum) = window_minimum {
                if !geometry_result_for_check(
                    super::overlap_above(&overlap, minimum),
                    check,
                    &layers,
                    findings,
                )? {
                    continue;
                }
                openings.push(aperture);
            }
            overlaps.push(overlap);
        }
        let query = || {
            if window_minimum.is_some()
                && (openings.is_empty()
                    || combine_regions(openings)?.exact_component_regions()?.len() != 1)
            {
                return Ok(None);
            }
            if overlaps.is_empty() {
                return Ok(Some(Scalar::zero()));
            }
            Ok(Some(combine_regions(overlaps)?.try_area()?))
        };
        geometry_result_for_check(query(), check, &layers, findings)?
    }
}

/// Review copper profiles of area at least `min_copper_area`. A paste
/// profile contributes only when its filled overlap exceeds `min_area`.
/// Warn if the contributing full apertures form one opening and their
/// union covers strictly more than `max_single_aperture_ratio` of the pad.
/// A hole splitting the overlap cannot turn one opening into two.
/// Report the copper profile at its original index. An unavailable area,
/// Boolean or report blocks that pad, subject to shared layer failures.
pub fn thermal_pad_paste_windowpane_readiness(
    paste_name: &str,
    paste: &PcbRegion,
    copper_name: &str,
    copper: &PcbRegion,
    min_copper_area: &Scalar,
    max_single_aperture_ratio: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    /// Label excessive pad coverage by a single paste opening and failures to
    /// determine aperture count or coverage.
    const CHECK: &str = "thermal-pad-paste-windowpane-readiness";
    let layers = [paste_name, copper_name];
    review_layers(CHECK, &layers, |findings| {
        let mut apertures = Apertures::new(paste_name, paste)?;
        for (i, profile) in copper.native_profiles()?.into_iter().enumerate() {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            let eligible = profile
                .area(copper_name)
                .and_then(|area| Ok(try_compare(&area, min_copper_area)?.is_ge().then_some(area)));
            let Some(Some(area)) = geometry_result_for_check(eligible, CHECK, &layers, findings)
            else {
                continue;
            };
            let island = profile.region(copper_name);
            let Some(covered) =
                apertures.coverage(&island, copper_name, CHECK, Some(min_area), findings)
            else {
                continue;
            };
            let review = || {
                let ratio = try_divide(&covered, &area)?;
                if try_compare(&ratio, max_single_aperture_ratio)?.is_le() {
                    return Ok(None);
                }
                Ok(Some(Violation::new(
                    CHECK,
                    Severity::Warning,
                    vec![paste_name.into(), copper_name.into()],
                    Some(i),
                    multipolygon_to_shapes_scalar(&profile.report(copper_name)?, min_area)?,
                    Vec::new(),
                    Some(format!(
                        "large copper island has one paste aperture with ratio {ratio:#.3}; review windowpane paste reduction for thermal pad solder voiding",
                        ratio = ratio.diagnostic_decimal(-256),
                    )),
                )))
            };
            if let Some(Some(hit)) = geometry_result_for_check(review(), CHECK, &layers, findings) {
                findings.push(hit);
            }
        }
        log::trace!(
            "{CHECK}: paste={paste_name} copper={copper_name} paste_apertures={} paste_buckets={} candidate_apertures={} violations={}",
            apertures.parts.len(),
            apertures.index.bucket_count(),
            apertures.candidates,
            findings.len()
        );
        Ok(())
    })
}

/// Printability decisions over one aperture's native area and axis spans.
#[derive(Clone, Copy)]
enum Printability<'a> {
    /// Estimate rectangular wall area using a positive stencil thickness.
    Area {
        /// Configured stencil thickness. Nonpositive values disable this review.
        thickness: &'a Scalar,
        /// Inclusive lower bound on opening area divided by wall area.
        minimum: &'a Scalar,
    },
    /// Limit bounding-box elongation independently of thickness.
    Aspect {
        /// Inclusive upper bound on long span divided by short span.
        maximum: &'a Scalar,
    },
}

impl Printability<'_> {
    /// Require positive spans and area above the strict reporting gate.
    /// Compute a diagnostic only when the configured bound is violated.
    fn message(
        self,
        profile: NativeProfile<'_>,
        layer: &str,
        min_area: &Scalar,
    ) -> Result<Option<String>, PcbGeometryUncertainty> {
        let area = profile.area(layer)?;
        if try_compare(&area, min_area)?.is_le() {
            return Ok(None);
        }
        let Some([x0, y0, x1, y1]) = profile.bounds(layer)? else {
            return Ok(None);
        };
        let width = x1 - x0;
        let height = y1 - y0;
        match self {
            Self::Area { thickness, minimum } => {
                if try_compare(&width, &Scalar::zero())?.is_le()
                    || try_compare(&height, &Scalar::zero())?.is_le()
                {
                    return Ok(None);
                }
                let wall_area = Scalar::from(2) * (width + height) * thickness;
                let ratio = try_divide(&area, &wall_area)?;
                if try_compare(&ratio, minimum)?.is_ge() {
                    return Ok(None);
                }
                Ok(Some(format!(
                    "stencil aperture area ratio {area_ratio:#.3} is below minimum {min_area_ratio:#.3}; review stencil thickness, aperture size, or paste release process",
                    area_ratio = ratio.diagnostic_decimal(-256),
                    min_area_ratio = minimum.diagnostic_decimal(-256),
                )))
            }
            Self::Aspect { maximum } => {
                let (short, long) = if try_compare(&width, &height)?.is_le() {
                    (width, height)
                } else {
                    (height, width)
                };
                if try_compare(&short, &Scalar::zero())?.is_le() {
                    return Ok(None);
                }
                let ratio = try_divide(&long, &short)?;
                if try_compare(&ratio, maximum)?.is_le() {
                    return Ok(None);
                }
                Ok(Some(format!(
                    "paste aperture aspect ratio {aspect_ratio:#.3} exceeds {max_aspect_ratio:#.3}; review stencil release and slumping risk",
                    aspect_ratio = ratio.diagnostic_decimal(-256),
                    max_aspect_ratio = maximum.diagnostic_decimal(-256),
                )))
            }
        }
    }

    /// Classify before projecting. Preserve a failed measurement or report
    /// between the independent results on either side of the profile.
    fn review(self, layer: &str, paste: &PcbRegion, min_area: &Scalar) -> Vec<Violation> {
        let check = match self {
            Self::Area { .. } => "stencil-area-ratio-readiness",
            Self::Aspect { .. } => "paste-aperture-aspect-ratio-readiness",
        };
        review_layers(check, &[layer], |findings| {
            if let Self::Area { thickness, .. } = self
                && try_compare(thickness, &Scalar::zero())?.is_le()
            {
                return Ok(());
            }
            for (i, profile) in paste.native_profiles()?.into_iter().enumerate() {
                if hypersolve::work_budget::exhaustion().is_some() {
                    break;
                }
                let review = || {
                    let Some(message) = self.message(profile, layer, min_area)? else {
                        return Ok(None);
                    };
                    Ok(Some(Violation::new(
                        check,
                        Severity::Warning,
                        vec![layer.into()],
                        Some(i),
                        multipolygon_to_shapes_scalar(&profile.report(layer)?, min_area)?,
                        Vec::new(),
                        Some(message),
                    )))
                };
                if let Some(Some(hit)) =
                    geometry_result_for_check(review(), check, &[layer], findings)
                {
                    findings.push(hit);
                }
            }
            Ok(())
        })
    }
}

/// Warn below `min_area_ratio` for apertures strictly above `min_area`.
/// Divide native filled area by `2 * (width + height) * stencil_thickness`
/// using axis-aligned bounds. The rectangular wall estimate omits internal
/// walls. Nonpositive thickness disables review. An unresolved thickness
/// blocks the layer. Other measurement and report failures stay local to
/// each profile unless shared work is denied.
pub fn stencil_area_ratio_readiness(
    paste_name: &str,
    paste: &PcbRegion,
    stencil_thickness: &Scalar,
    min_area_ratio: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    Printability::Area {
        thickness: stencil_thickness,
        minimum: min_area_ratio,
    }
    .review(paste_name, paste, min_area)
}

/// Warn above `max_aspect_ratio` for apertures strictly above `min_area`.
/// Divide the longer axis-aligned span by the shorter positive span.
/// This proxy depends on orientation and does not measure local width.
/// Measurement and projection failures stay local to each profile unless
/// the source layer or shared budget fails.
pub fn paste_aperture_aspect_ratio_readiness(
    paste_name: &str,
    paste: &PcbRegion,
    max_aspect_ratio: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    Printability::Aspect {
        maximum: max_aspect_ratio,
    }
    .review(paste_name, paste, min_area)
}

/// One copper profile eligible for a two-terminal comparison.
struct Pad<'a> {
    /// Index in the complete source, before the area filter.
    index: usize,
    /// Native material used for coverage and pair reports.
    profile: NativeProfile<'a>,
    /// Midpoint of the bounding box, which can lie outside the material.
    center: [Scalar; 2],
    /// Positive filled area used for size and coverage comparisons.
    area: Scalar,
    /// One attempt per participating pad in this review. A stored absence
    /// means the failure has already been recorded. No state survives a retry.
    ratio: std::cell::OnceCell<Option<Scalar>>,
}

impl<'a> Pad<'a> {
    /// Keep profiles strictly above the area gate with a certified center.
    fn measure(
        index: usize,
        profile: NativeProfile<'a>,
        layer: &str,
        min_area: &Scalar,
    ) -> Result<Option<Self>, PcbGeometryUncertainty> {
        let area = profile.area(layer)?;
        if try_compare(&area, min_area)?.is_le() {
            return Ok(None);
        }
        let Some(bounds) = profile.bounds(layer)? else {
            return Ok(None);
        };
        Ok(Some(Self {
            index,
            profile,
            center: bounds_center(&bounds),
            area,
            ratio: Default::default(),
        }))
    }

    /// Include equality at both the center distance and the 3:2 area limit.
    fn pairs_with(&self, other: &Self, gap: &Scalar) -> Result<bool, PcbGeometryUncertainty> {
        if !points_within_radius(&self.center, &other.center, gap)? {
            return Ok(false);
        }
        let (larger, smaller) = if try_compare(&self.area, &other.area)?.is_ge() {
            (&self.area, &other.area)
        } else {
            (&other.area, &self.area)
        };
        Ok(try_compare(&try_divide(larger, smaller)?, &scalar("1.5"))?.is_le())
    }

    /// Compute coverage only for geometrically eligible pairs. One failed
    /// pad blocks its dependent pairs without repeating the same diagnostic.
    fn coverage_ratio(
        &self,
        paste: &mut Apertures<'_>,
        copper: &str,
        check: &str,
        findings: &mut Vec<Violation>,
    ) -> Option<&Scalar> {
        self.ratio
            .get_or_init(|| {
                let area =
                    paste.coverage(&self.profile.region(copper), copper, check, None, findings)?;
                geometry_result_for_check(
                    try_divide(&area, &self.area),
                    check,
                    &[paste.name, copper],
                    findings,
                )
            })
            .as_ref()
    }
}

/// Compare copper profiles strictly above `min_area`. A pair needs a
/// bounding-box center distance at most `max_pair_gap` and a larger to
/// smaller area ratio at most 1.5. Warn when the absolute difference in
/// paste-covered fractions exceeds `max_ratio_delta`. Repeated paste counts
/// once. The report uses the union and the earlier source index. A negative
/// gap selects no pair. Failed measurements block dependent pairs only,
/// subject to layer validity and shared work. No footprint identity is inferred.
pub fn tombstone_paste_imbalance_readiness(
    paste_name: &str,
    paste: &PcbRegion,
    copper_name: &str,
    copper: &PcbRegion,
    max_pair_gap: &Scalar,
    max_ratio_delta: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    /// Identify paste coverage imbalance on nearby pads of comparable area,
    /// including uncertainty in pairing or measuring them.
    const CHECK: &str = "tombstone-paste-imbalance-readiness";
    let layers = [paste_name, copper_name];
    review_layers(CHECK, &layers, |findings| {
        let profiles = copper.native_profiles()?;
        let mut apertures = Apertures::new(paste_name, paste)?;
        let mut pads = Vec::new();
        for (i, profile) in profiles.into_iter().enumerate() {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            if let Some(Some(pad)) = geometry_result_for_check(
                Pad::measure(i, profile, copper_name, min_area),
                CHECK,
                &layers,
                findings,
            ) {
                pads.push(pad);
            }
        }
        let centers =
            NativePointSpatialIndex::new(pads.iter().map(|pad| &pad.center), max_pair_gap)?;
        let mut pairs = 0;
        'pads: for (i, left) in pads.iter().enumerate() {
            for j in centers.later_candidates_near(i)? {
                if hypersolve::work_budget::exhaustion().is_some() {
                    break 'pads;
                }
                let right = &pads[j];
                pairs += 1;
                if geometry_result_for_check(
                    left.pairs_with(right, max_pair_gap),
                    CHECK,
                    &layers,
                    findings,
                ) != Some(true)
                {
                    continue;
                }
                let Some(a) = left.coverage_ratio(&mut apertures, copper_name, CHECK, findings)
                else {
                    continue;
                };
                let Some(b) = right.coverage_ratio(&mut apertures, copper_name, CHECK, findings)
                else {
                    continue;
                };
                let delta = (a - b).abs();
                let Some(order) = geometry_result_for_check(
                    try_compare(&delta, max_ratio_delta),
                    CHECK,
                    &layers,
                    findings,
                ) else {
                    continue;
                };
                if order.is_le() {
                    continue;
                }
                let Some(combined) = record_result(
                    findings,
                    union_for_check(
                        &left.profile.region(copper_name),
                        &right.profile.region(copper_name),
                        CHECK,
                        vec![paste_name.into(), copper_name.into()],
                    ),
                ) else {
                    continue;
                };
                let shapes = combined
                    .try_to_multipolygon()
                    .and_then(|report| multipolygon_to_shapes_scalar(&report, min_area));
                let Some(shapes) = geometry_result_for_check(shapes, CHECK, &layers, findings)
                else {
                    continue;
                };
                findings.push(Violation::new(
                    CHECK,
                    Severity::Warning,
                    vec![paste_name.into(), copper_name.into()],
                    Some(left.index),
                    shapes,
                    Vec::new(),
                    Some(format!(
                        "neighboring small copper islands have paste ratio imbalance {delta:#.3}; review tombstoning risk on two-terminal components",
                        delta = delta.diagnostic_decimal(-256),
                    )),
                ));
            }
        }
        log::trace!(
            "{CHECK}: paste={paste_name} copper={copper_name} islands={} paste_buckets={} paste_candidate_polygons={} pair_buckets={} candidate_pairs={pairs} max_pair_gap={:#.6} violations={}",
            pads.len(),
            apertures.index.bucket_count(),
            apertures.candidates,
            centers.bucket_count(),
            max_pair_gap.diagnostic_decimal(-256),
            findings.len()
        );
        Ok(())
    })
}

/// Review vias in board order on selected copper layers, or all layers
/// when the filter is empty. Use the first plated drill with an equal
/// optional net and center distance at most the greater of its diameter
/// and 0.05 mm. An undecided earlier match blocks that via. With no match,
/// use via copper as a proxy. Warn for filled paste intersections with
/// a component strictly above `min_area` and a finite via anchor.
/// Independent results survive local failures unless shared work is denied.
/// Fill, cap and tenting intent require separate evidence.
pub fn paste_via_exposure_readiness(
    paste_name: &str,
    paste: &PcbRegion,
    board: &BoardModel,
    selected_layers: &[String],
    min_area: &Scalar,
) -> Vec<Violation> {
    /// Associate paste exposure warnings and failed intersections with the via
    /// opening review, even when via copper stands in for an unmatched drill.
    const CHECK: &str = "paste-via-exposure-readiness";
    review_layers(CHECK, &[paste_name], |findings| {
        let mut apertures = Apertures::new(paste_name, paste)?;
        let mut vias = 0;
        for via in selected_copper_features(board, selected_layers)
            .into_iter()
            .filter(|f| f.kind == CopperKind::Via)
        {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            vias += 1;
            let layers = [paste_name, via.layer.as_str()];
            let opening = matching_plated_drill(board, via).and_then(|matched| match matched {
                Some(drill) => Ok((
                    super::drill::drill_keepout_region(
                        drill,
                        drill_radius(&drill.diameter)?,
                        "via drill opening",
                    )?,
                    "a parsed via opening",
                )),
                None => Ok((via.region.clone(), "via copper used as an opening proxy")),
            });
            let Some((opening, source)) =
                geometry_result_for_check(opening, CHECK, &layers, findings)
            else {
                continue;
            };
            if geometry_result_for_check(opening.try_is_empty(), CHECK, &layers, findings)
                != Some(false)
            {
                continue;
            }
            let candidates = apertures.near(&opening)?;
            if candidates.is_empty() {
                continue;
            }
            let selected = candidates
                .into_iter()
                .map(|i| apertures.parts[i].region(paste_name))
                .collect::<Vec<_>>();
            let material = regions_to_profile(
                &selected.iter().collect::<Vec<_>>(),
                Some(LayerMetadata {
                    name: paste_name.into(),
                }),
            );
            let Some(material) = geometry_result_for_check(material, CHECK, &layers, findings)
            else {
                continue;
            };
            let Some(overlap) = record_result(
                findings,
                intersection_for_check(
                    &material,
                    &opening,
                    CHECK,
                    vec![paste_name.into(), via.layer.clone()],
                ),
            ) else {
                continue;
            };
            let review = || {
                let mut shapes = Vec::new();
                for part in overlap.native_profiles()? {
                    shapes.extend(part.shapes_above(paste_name, min_area)?);
                }
                if shapes.is_empty() {
                    return Ok(None);
                }
                Ok(Some(Violation::new(
                    CHECK,
                    Severity::Warning,
                    vec![paste_name.into(), via.layer.clone()],
                    None,
                    shapes,
                    vec![report_point(&via.location)?],
                    Some(format!(
                        "paste aperture overlaps {source}; confirm via fill, cap, tent, or stencil keepout to avoid solder wicking"
                    )),
                )))
            };
            if let Some(Some(hit)) = geometry_result_for_check(review(), CHECK, &layers, findings) {
                findings.push(hit);
            }
        }
        log::trace!(
            "{CHECK}: paste={paste_name} vias={vias} paste_apertures={} paste_buckets={} candidate_apertures={} selected_layers={}",
            apertures.parts.len(),
            apertures.index.bucket_count(),
            apertures.candidates,
            selected_layers.len()
        );
        Ok(())
    })
}

/// Select the first eligible drill in board order. The search radius
/// uses the full diameter with a 0.05 mm floor. Skip irrelevant nets and
/// unplated holes before arithmetic. A failed comparison stops the scan.
fn matching_plated_drill<'a>(
    board: &'a BoardModel,
    feature: &CopperFeature,
) -> Result<Option<&'a DrillFeature>, crate::PcbGeometryUncertainty> {
    crate::operations::evaluate("matching-plated-drill", None, || {
        let minimum_radius = crate::scalar::scalar("0.05");
        for drill in &board.drills {
            if !drill.plated || drill.net != feature.net {
                continue;
            }
            let matching_radius =
                if crate::scalar::try_compare(&drill.diameter, &minimum_radius)?.is_ge() {
                    &drill.diameter
                } else {
                    &minimum_radius
                };
            if super::measurements::points_within_radius(
                &drill.location,
                &feature.location,
                matching_radius,
            )? {
                return Ok(Some(drill));
            }
        }
        Ok(None)
    })
}

#[cfg(test)]
#[path = "stencil_point_regressions.rs"]
mod stencil_point_regressions;

#[cfg(test)]
mod tests;
