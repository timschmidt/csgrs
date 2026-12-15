//! Advisory duplicate detection for board profiles and retained layer islands.
//!
//! Compare positive native areas and their shared material, holes included.
//! This tolerance is specific to accidental re-export. Containment and
//! cutout ownership never depend on this heuristic.

use super::{
    BOARD_OUTLINE_GEOMETRY_TOLERANCE, areas_approximately_equal_scalar, bounds_within_clearance,
    push_unique_location,
};
use crate::checks::{
    intersection_for_check, measurements, record_result, review_layers,
    spatial::NativeRegionSpatialIndex,
};
use crate::geometry::{Polygon, SourceGridFacts};
use crate::projection::NativeProfile;
use crate::report::{Severity, Violation};
use crate::{PcbRegion, Scalar};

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
        if crate::scalar::try_compare(&left_area, &Scalar::zero())?.is_le()
            || crate::scalar::try_compare(&right_area, &Scalar::zero())?.is_le()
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
            && (crate::scalar::try_compare(
                &(&left_area - &upper_bound),
                &tolerance_area_scalar(&left_area)?,
            )
            .is_ok_and(|order| order.is_gt())
                || crate::scalar::try_compare(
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
                crate::scalar::try_compare(&left_delta, &tolerance_area_scalar(&left_area)?)?
                    .is_le()
                    && crate::scalar::try_compare(
                        &right_delta,
                        &tolerance_area_scalar(&right_area)?,
                    )?
                    .is_le(),
            )
        })(),
        requested_check,
        layers,
    )
}

/// Bound shared material by the intersection of certified boxes.
/// A failed order simply skips this rejection.
fn overlap_area_upper_bound(
    left: &[Scalar; 4],
    right: &[Scalar; 4],
) -> Result<Scalar, crate::PcbGeometryUncertainty> {
    let mut area = Scalar::one();
    for axis in 0..2 {
        let lower = if crate::scalar::try_compare(&left[axis], &right[axis])?.is_ge() {
            &left[axis]
        } else {
            &right[axis]
        };
        let upper = if crate::scalar::try_compare(&left[axis + 2], &right[axis + 2])?.is_le() {
            &left[axis + 2]
        } else {
            &right[axis + 2]
        };
        if crate::scalar::try_compare(upper, lower)?.is_le() {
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
    if crate::scalar::try_compare(&scaled, &floor)?.is_ge() {
        Ok(scaled)
    } else {
        Ok(floor)
    }
}
