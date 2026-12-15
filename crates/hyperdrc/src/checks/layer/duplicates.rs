//! Advisory duplicate detection for board profiles, layer islands and complete layer fills.
//!
//! Compare positive native areas and their shared material, holes included.
//! This tolerance is specific to accidental re-export. Containment and
//! cutout ownership never depend on this heuristic.

use super::sanity::{SANITY, profile_marker, source_result, subject};
use super::{BOARD_OUTLINE_GEOMETRY_TOLERANCE, bounds_within_clearance, push_unique_location};
use crate::checks::{
    intersection_for_check, measurements, record_result, required_geometry_for_check,
    review_layers,
    spatial::{LayerPolygonSpatialIndex, NativeRegionSpatialIndex},
};
#[cfg(test)]
use crate::geometry::Polygon;
use crate::geometry::SourceGridFacts;
use crate::projection::NativeProfile;
use crate::report::{Severity, Violation};
use crate::scalar::try_compare;
use crate::{PcbGeometryUncertainty, PcbRegion, Scalar};

/// Minimum inclusive share of each whole layer covered by its peer.
const DUPLICATE_LAYER_OVERLAP_RATIO: &str = "0.999999";
/// Report group for repeated outline profiles.
const CHECK: &str = "board-outline-duplicate-readiness";

/// Warn once when two positive-area outline profiles appear duplicated.
///
/// Require native boxes that can overlap and an area difference no
/// greater than `1e-6 * max(1, A, B)`. The area missing from their
/// intersection may be at most `max(1e-12, 1e-9 * area)` for each
/// profile. These allowances can include distinct contours. They are
/// unrelated to the exact containment test for cutouts.
///
/// Group available box centers for display. One profile can have several
/// partners, and coincident markers can represent more than one pair.
pub fn board_outline_duplicate_readiness(layer_name: &str, outline: &PcbRegion) -> Vec<Violation> {
    board_outline_duplicate_readiness_with_grid(
        layer_name,
        outline,
        SourceGridFacts::PRIMITIVE_FLOAT_EDGE,
    )
}

/// Apply [`board_outline_duplicate_readiness`] to native inputs without
/// re-lifting them on the supplied grid. A missing optional marker leaves
/// a warning intact. Required comparison failures are blocking findings
/// alongside independent pairs. Shared work denial blocks the batch.
pub fn board_outline_duplicate_readiness_with_grid(
    layer_name: &str,
    outline: &PcbRegion,
    _grid: SourceGridFacts,
) -> Vec<Violation> {
    review_layers(CHECK, &[layer_name], |findings| {
        let profiles = outline.native_profiles()?;
        let tolerance = crate::scalar::scalar(BOARD_OUTLINE_GEOMETRY_TOLERANCE);
        let zero = Scalar::zero();
        let index = NativeRegionSpatialIndex::from_profiles(&profiles, layer_name, &zero);
        let mut found = false;
        let mut locations = Vec::new();
        for (i, &left) in profiles.iter().enumerate() {
            for j in index.later_candidates_near(i, &zero) {
                let duplicate = profiles_are_duplicate(
                    left,
                    profiles[j],
                    &tolerance,
                    CHECK,
                    vec![layer_name.to_owned()],
                );
                if record_result(findings, duplicate) == Some(true) {
                    found = true;
                    if let Ok(Some(bounds)) = left.bounds(layer_name)
                        && let Ok(marker) =
                            measurements::report_point(&measurements::bounds_center(&bounds))
                    {
                        push_unique_location(&mut locations, marker);
                    }
                    break;
                }
            }
        }
        if found {
            findings.push(Violation::new(
                CHECK,
                Severity::Warning,
                vec![layer_name.to_owned()],
                None,
                Vec::new(),
                locations,
                Some("board outline contains duplicate contour geometry".to_string()),
            ));
        }
        Ok(())
    })
}

/// Run the common advisory overlap test on two retained layer islands.
#[cfg(test)]
pub(super) fn polygons_are_duplicate(
    left: &Polygon<f64>,
    right: &Polygon<f64>,
    tolerance: &Scalar,
    requested_check: &str,
    layers: Vec<String>,
) -> Result<bool, Box<Violation>> {
    profiles_are_duplicate(
        NativeProfile::Retained(left),
        NativeProfile::Retained(right),
        tolerance,
        requested_check,
        layers,
    )
}

/// Reject proved separation before measuring either area. If the native
/// box overlap cannot rule out duplication, require the actual shared
/// material and check each side against its own tolerance.
fn profiles_are_duplicate(
    left: NativeProfile<'_>,
    right: NativeProfile<'_>,
    tolerance: &Scalar,
    requested_check: &str,
    layers: Vec<String>,
) -> Result<bool, Box<Violation>> {
    let name = layers.first().map_or(requested_check, String::as_str);
    let boxes = (left.bounds(name), right.bounds(name));
    if let (Ok(Some(a)), Ok(Some(b))) = &boxes
        && !bounds_within_clearance(a, b, &Scalar::zero())
    {
        return Ok(false);
    }
    let measured = (|| {
        let left_area = left.area(name)?;
        let right_area = right.area(name)?;
        if try_compare(&left_area, &Scalar::zero())?.is_le()
            || try_compare(&right_area, &Scalar::zero())?.is_le()
            || !areas_approximately_equal_scalar(&left_area, &right_area, tolerance)?
        {
            return Ok(None);
        }
        // Every intersection is contained in the intersection of the native
        // bounds. If even that upper bound misses the existing area tolerance,
        // these polygons cannot be duplicates. Unavailable bounds or orders
        // leave the pair for the required intersection; they must not turn
        // this optional proof into a new prerequisite for a decided result.
        if let (Ok(Some(a)), Ok(Some(b))) = &boxes
            && let Ok(upper_bound) = overlap_area_upper_bound(a, b)
            && (try_compare(
                &(&left_area - &upper_bound),
                &tolerance_area_scalar(&left_area)?,
            )
            .is_ok_and(|order| order.is_gt())
                || try_compare(
                    &(&right_area - &upper_bound),
                    &tolerance_area_scalar(&right_area)?,
                )
                .is_ok_and(|order| order.is_gt()))
        {
            return Ok(None);
        }
        Ok(Some((left_area, right_area)))
    })();
    let Some((left_area, right_area)) =
        crate::checks::required_geometry_for_check(measured, requested_check, layers.clone())?
    else {
        return Ok(false);
    };
    let shared = intersection_for_check(
        &left.region(name),
        &right.region(name),
        requested_check,
        layers.clone(),
    )?;
    let overlap = crate::checks::required_geometry_for_check(
        shared.try_area(),
        requested_check,
        layers.clone(),
    )?;
    crate::checks::required_geometry_for_check(
        (|| {
            let left_delta = (&left_area - &overlap).abs();
            let right_delta = (&right_area - &overlap).abs();
            Ok(
                try_compare(&left_delta, &tolerance_area_scalar(&left_area)?)?.is_le()
                    && try_compare(&right_delta, &tolerance_area_scalar(&right_area)?)?.is_le(),
            )
        })(),
        requested_check,
        layers,
    )
}

/// Bound shared material by the intersection of certified boxes.
/// This equals shared area for two filled axis-aligned rectangles.
/// Failed ordering disables optional rejection and blocks required measurement.
pub(super) fn overlap_area_upper_bound(
    left: &[Scalar; 4],
    right: &[Scalar; 4],
) -> Result<Scalar, crate::PcbGeometryUncertainty> {
    let mut area = Scalar::one();
    for axis in 0..2 {
        let lower = if try_compare(&left[axis], &right[axis])?.is_ge() {
            &left[axis]
        } else {
            &right[axis]
        };
        let upper = if try_compare(&left[axis + 2], &right[axis + 2])?.is_le() {
            &left[axis + 2]
        } else {
            &right[axis + 2]
        };
        if try_compare(upper, lower)?.is_le() {
            return Ok(Scalar::zero());
        }
        area *= upper - lower;
    }
    Ok(area)
}

/// Allow one billionth of the profile area with a 1e-12 square mm floor.
fn tolerance_area_scalar(area: &Scalar) -> Result<Scalar, crate::PcbGeometryUncertainty> {
    let scaled = area.abs() * crate::scalar::scalar("0.000000001");
    let floor = crate::scalar::scalar("0.000000000001");
    if try_compare(&scaled, &floor)?.is_ge() {
        Ok(scaled)
    } else {
        Ok(floor)
    }
}

/// Compare absolute area differences inclusively, scaling tolerance by the
/// larger magnitude or one square millimeter for small profiles.
fn areas_approximately_equal_scalar(
    left_area: &Scalar,
    right_area: &Scalar,
    tolerance: &Scalar,
) -> Result<bool, crate::PcbGeometryUncertainty> {
    let diff = (left_area - right_area).abs();
    let mut scale = left_area.abs();
    if try_compare(&right_area.abs(), &scale)?.is_gt() {
        scale = right_area.abs();
    }
    if try_compare(&scale, &crate::scalar::scalar("1"))?.is_lt() {
        scale = crate::scalar::scalar("1");
    }
    Ok(try_compare(&diff, &(tolerance * scale))?.is_le())
}

/// Require every corresponding box extremum to agree within the absolute tolerance.
fn bounds_approximately_equal_scalar(
    left: &[Scalar; 4],
    right: &[Scalar; 4],
    tolerance: &Scalar,
) -> Result<bool, crate::PcbGeometryUncertainty> {
    for index in 0..4 {
        if try_compare(&(&left[index] - &right[index]).abs(), tolerance)?.is_gt() {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Warn once for repeated positive-area profiles strictly above `min_area`.
/// Repeated flashes and overlapping authored contours are examined before
/// union. Generated profiles use the material components and their holes.
/// Apply the same overlap tolerances as [`board_outline_duplicate_readiness`].
///
/// A missing optional marker leaves the warning intact. A failed area
/// or pair measurement adds geometry uncertainty without clearing other
/// pairs. Shared work denial blocks the batch. Dense inputs may require
/// quadratic work.
pub fn duplicate_layer_island_readiness(
    layer_name: &str,
    region: &PcbRegion,
    min_area: &Scalar,
) -> Vec<Violation> {
    let layers = [layer_name];
    review_layers(SANITY, &layers, |findings| {
        let comparable = region
            .native_profiles()?
            .into_iter()
            .enumerate()
            .filter_map(|(index, profile)| {
                let pass = profile
                    .area(layer_name)
                    .and_then(|a| try_compare(&a, min_area));
                source_result(pass, &layers, || vec![subject("profile", index)], findings)?
                    .is_gt()
                    .then_some(profile)
            })
            .collect::<Vec<_>>();
        let index = LayerPolygonSpatialIndex::from_profiles(&comparable, layer_name);
        let tolerance = crate::scalar::scalar(BOARD_OUTLINE_GEOMETRY_TOLERANCE);
        let mut found = false;
        let mut locations = Vec::new();
        for (i, &left) in comparable.iter().enumerate() {
            for j in index.later_candidates_near(i, 0.) {
                let duplicate = profiles_are_duplicate(
                    left,
                    comparable[j],
                    &tolerance,
                    SANITY,
                    vec![layer_name.to_owned()],
                );
                if record_result(findings, duplicate) == Some(true) {
                    found = true;
                    if let Some(point) = profile_marker(left, layer_name) {
                        push_unique_location(&mut locations, point);
                    }
                    break;
                }
            }
        }
        log::trace!(
            "duplicate-layer island readiness: layer={layer_name} comparable_polygons={} buckets={} locations={}",
            comparable.len(),
            index.bucket_count(),
            locations.len()
        );
        if found {
            let message = "layer contains duplicate polygon island geometry; review for repeated flashes, duplicated contours, or stale CAM artifacts";
            findings.push(Violation::new(
                SANITY,
                Severity::Warning,
                vec![layer_name.to_owned()],
                None,
                Vec::new(),
                locations,
                Some(message.to_owned()),
            ));
        }
        Ok(())
    })
}

/// Compare whole layer fills for possible repeated manufacturing outputs.
///
/// Visit unordered pairs in lexical source-name order, retaining caller
/// order for ties. Repeated names carry zero-based occurrences in
/// the affected findings. Both native areas must exceed `min_area`. Compare each
/// box coordinate within 1e-6 mm and areas within `1e-6 * max(1, A, B)`.
/// Warn when each layer shares at least 99.9999% of its area with the
/// other. This advisory threshold allows distinct geometry.
///
/// Apply `min_area` again to each connected intersection before projecting
/// the qualifying shapes. Up to eight optional box centers come from the
/// first layer's source profiles. An empty shape list can still represent
/// a proved match. Failed source measurements block that layer's pairs.
/// Source failures retain the sorted input list and name the affected
/// layer as their subject. Pair failures keep their two labels. Shared work denial blocks the
/// entire review. Comparing all eligible layers takes quadratic pair work.
pub fn duplicate_layer_geometry_readiness<T>(
    layers: &[(String, T)],
    min_area: &Scalar,
) -> Vec<Violation>
where
    T: std::borrow::Borrow<PcbRegion>,
{
    let mut ordered = layers.iter().collect::<Vec<_>>();
    ordered.sort_by(|(a, _), (b, _)| a.cmp(b));
    let names = ordered
        .iter()
        .map(|(name, _)| name.as_str())
        .collect::<Vec<_>>();
    review_layers(SANITY, &names, |findings| {
        let mut prepared = Vec::new();
        for group in ordered.chunk_by(|a, b| a.0 == b.0) {
            for (index, (name, region)) in group.iter().enumerate() {
                let occurrence = (group.len() > 1).then_some(index);
                let candidate =
                    DuplicateLayer::prepare(name, region.borrow(), min_area, occurrence);
                let subjects = || {
                    let mut ids = vec![subject("layer", name)];
                    if let Some(i) = occurrence {
                        ids.push(subject("occurrence", i));
                    }
                    ids
                };
                if let Some(Some(layer)) = source_result(candidate, &names, subjects, findings) {
                    prepared.push(layer);
                }
            }
        }
        log::trace!(
            "duplicate-layer geometry readiness: input_layers={} comparable_layers={}",
            layers.len(),
            prepared.len()
        );
        let tolerance = crate::scalar::scalar(BOARD_OUTLINE_GEOMETRY_TOLERANCE);
        for (i, left) in prepared.iter().enumerate() {
            let mut markers = None;
            for right in &prepared[i + 1..] {
                let labels = [left.name, right.name];
                let mut pair = Vec::new();
                if let Some(Some((overlap, coverage))) =
                    record_result(&mut pair, left.compare(right, &tolerance))
                {
                    let shapes = super::material_shapes(
                        &overlap, left.name, min_area, SANITY, &labels, &mut pair,
                    );
                    let message = format!(
                        "layers appear to contain duplicate geometry ({:.6}% overlap by area); review for duplicate or stale fabrication outputs",
                        coverage * crate::scalar::scalar("100")
                    );
                    pair.push(Violation::new(
                        SANITY,
                        Severity::Warning,
                        labels.map(str::to_owned).into(),
                        None,
                        shapes,
                        markers.get_or_insert_with(|| left.locations()).clone(),
                        Some(message),
                    ));
                }
                for row in pair {
                    findings.push(left.identify_pair(right, row));
                }
            }
        }
        Ok(())
    })
}

/// Native measurements shared by all pairs involving a layer.
struct DuplicateLayer<'a> {
    /// Lexical key and report label.
    name: &'a str,
    /// Caller order within a repeated label, absent for a unique label.
    occurrence: Option<usize>,
    /// Authoritative filled set, retaining source profiles for markers.
    region: &'a PcbRegion,
    /// Regularized material area used as the coverage denominator.
    area: Scalar,
    /// Required native extrema in min X, min Y, max X, max Y order.
    bounds: [Scalar; 4],
}

impl<'a> DuplicateLayer<'a> {
    /// Validate the area gate before requiring nonempty native bounds.
    fn prepare(
        name: &'a str,
        region: &'a PcbRegion,
        minimum: &Scalar,
        occurrence: Option<usize>,
    ) -> Result<Option<Self>, PcbGeometryUncertainty> {
        let area = region.try_area()?;
        if try_compare(&area, minimum)?.is_le() {
            return Ok(None);
        }
        Ok(region.try_native_bounds()?.map(|bounds| Self {
            name,
            occurrence,
            region,
            area,
            bounds,
        }))
    }

    /// Disambiguate matched pairs and pair-local failures when names repeat.
    /// Leave the existing identities for uniquely labeled inputs unchanged.
    fn identify_pair(&self, other: &Self, row: Violation) -> Violation {
        if self.occurrence.is_none() && other.occurrence.is_none() {
            return row;
        }
        let mut ids = Vec::new();
        if let Some(i) = self.occurrence {
            ids.push(subject("left-layer-occurrence", i));
        }
        if let Some(i) = other.occurrence {
            ids.push(subject("right-layer-occurrence", i));
        }
        row.with_subjects(ids)
    }

    /// Require native box and area agreement before intersecting. Return
    /// the shared fill and the lower of the two exact coverage ratios.
    fn compare(
        &self,
        other: &Self,
        tolerance: &Scalar,
    ) -> Result<Option<(PcbRegion, Scalar)>, Box<Violation>> {
        let labels = || vec![self.name.to_owned(), other.name.to_owned()];
        let eligible = areas_approximately_equal_scalar(&self.area, &other.area, tolerance)
            .and_then(|same| {
                if !same {
                    return Ok(false);
                }
                bounds_approximately_equal_scalar(&self.bounds, &other.bounds, tolerance)
            });
        if !required_geometry_for_check(eligible, SANITY, labels())? {
            return Ok(None);
        }
        let overlap = intersection_for_check(self.region, other.region, SANITY, labels())?;
        let coverage = (|| {
            let area = overlap.try_area()?;
            let left = crate::scalar::try_divide(&area, &self.area)?;
            let right = crate::scalar::try_divide(&area, &other.area)?;
            let limit = crate::scalar::scalar(DUPLICATE_LAYER_OVERLAP_RATIO);
            if try_compare(&left, &limit)?.is_lt() || try_compare(&right, &limit)?.is_lt() {
                return Ok(None);
            }
            Ok(Some(if try_compare(&left, &right)?.is_le() {
                left
            } else {
                right
            }))
        })();
        Ok(required_geometry_for_check(coverage, SANITY, labels())?.map(|ratio| (overlap, ratio)))
    }

    /// Omit unavailable optional anchors and stop after eight finite
    /// source centers. A failed optional view cannot negate a match.
    fn locations(&self) -> Vec<[f64; 2]> {
        let Ok(profiles) = self.region.native_profiles() else {
            return Vec::new();
        };
        profiles
            .into_iter()
            .filter_map(|p| profile_marker(p, self.name))
            .take(8)
            .collect()
    }
}
