//! Native distances, axis-aligned envelopes and report coordinates for readiness checks.
//!
//! Keep comparisons in the input coordinate system. A successful strict query
//! describes the retained model, which may itself be a proxy for a source feature.
//! Only report projections round to binary64. Guarded queries propagate a denied
//! shared solver budget. They impose no separate limit on input size or iteration.

use crate::{PcbGeometryUncertainty, PcbRegion, Scalar};

/// Halve a nonnegative diameter, including zero. A negative diameter or
/// an unresolved sign fails before the radius enters a distance calculation.
pub(super) fn drill_radius(diameter: &Scalar) -> Result<Scalar, PcbGeometryUncertainty> {
    if crate::scalar::try_compare(diameter, &Scalar::zero())?.is_lt() {
        return Err(crate::operations::failure(
            "drill-radius",
            None,
            "negative drill diameter",
        ));
    }
    Ok(crate::scalar::half(diameter))
}

/// Signed edge gap of the retained circular drill proxies. Negative gaps mean
/// overlap. Invalid radii and unavailable native distances remain failures.
pub(super) fn drill_edge_gap(
    left: &crate::kicad::DrillFeature,
    right: &crate::kicad::DrillFeature,
) -> Result<Scalar, PcbGeometryUncertainty> {
    crate::operations::evaluate("drill-edge-gap", None, || {
        let left_radius = drill_radius(&left.diameter)?;
        let right_radius = drill_radius(&right.diameter)?;
        let dx = &left.location[0] - &right.location[0];
        let dy = &left.location[1] - &right.location[1];
        let distance = Scalar::hypot2(&dx, &dy)
            .map_err(|error| crate::operations::failure("drill-edge-gap", None, error))?;
        Ok(distance - left_radius - right_radius)
    })
}

/// Required closed-radius predicate over retained native coordinates. Squared
/// comparison avoids introducing a square root merely to decide a threshold.
pub(super) fn points_within_radius(
    left: &[Scalar; 2],
    right: &[Scalar; 2],
    radius: &Scalar,
) -> Result<bool, PcbGeometryUncertainty> {
    compare_point_radius(left, right, radius, true)
}

/// Strict radius comparison; a nonpositive radius cannot contain a point.
pub(super) fn points_closer_than_radius(
    left: &[Scalar; 2],
    right: &[Scalar; 2],
    radius: &Scalar,
) -> Result<bool, PcbGeometryUncertainty> {
    compare_point_radius(left, right, radius, false)
}

/// Reject a negative radius before squaring. Zero can admit coincident points
/// only for a closed ball. Propagate undecided signs and distance comparisons
/// even when called from a preview context.
fn compare_point_radius(
    left: &[Scalar; 2],
    right: &[Scalar; 2],
    radius: &Scalar,
    closed: bool,
) -> Result<bool, PcbGeometryUncertainty> {
    crate::operations::evaluate("point-radius-comparison", None, || {
        let sign = crate::scalar::try_compare(radius, &Scalar::zero())?;
        if sign.is_lt() || (!closed && sign.is_eq()) {
            return Ok(false);
        }
        let dx = &left[0] - &right[0];
        let dy = &left[1] - &right[1];
        let squared_distance = &dx * &dx + &dy * &dy;
        let order = crate::scalar::try_compare(&squared_distance, &(radius * radius))?;
        Ok(if closed { order.is_le() } else { order.is_lt() })
    })
}

/// Stop at the first certified match, even after an unresolved candidate.
/// Otherwise return the first error, or `false` if all candidates were
/// rejected or the input was empty. The predicate owns its work checks.
pub(super) fn any_match<T, E>(
    candidates: impl IntoIterator<Item = T>,
    mut predicate: impl FnMut(T) -> Result<bool, E>,
) -> Result<bool, E> {
    let mut uncertainty = None;
    for candidate in candidates {
        match predicate(candidate) {
            Ok(true) => return Ok(true),
            Ok(false) => {}
            Err(error) => {
                uncertainty.get_or_insert(error);
            }
        }
    }
    uncertainty.map_or(Ok(false), Err)
}

/// Compute the Euclidean distance between two native XY anchors. A failed
/// hypotenuse construction or missing strict receipt remains an uncertainty.
pub(super) fn point_distance(
    left: &[Scalar; 2],
    right: &[Scalar; 2],
) -> Result<Scalar, PcbGeometryUncertainty> {
    crate::operations::evaluate("point-distance", None, || {
        Scalar::hypot2(&(&left[0] - &right[0]), &(&left[1] - &right[1]))
            .map_err(|error| crate::operations::failure("point-distance", None, error))
    })
}

/// Bisect both native coordinate intervals without projecting their sum.
pub(super) fn bounds_center(bounds: &[Scalar; 4]) -> [Scalar; 2] {
    [
        crate::scalar::half(&(&bounds[0] + &bounds[2])),
        crate::scalar::half(&(&bounds[1] + &bounds[3])),
    ]
}

/// Midpoint of the native bounding box, absent for an empty polygon. This
/// anchor can lie outside a concave polygon or in a hole. Propagate any
/// source or bounds failure before constructing either coordinate.
pub(super) fn polygon_center_scalar(
    polygon: &crate::geometry::Polygon<f64>,
) -> Result<Option<[Scalar; 2]>, PcbGeometryUncertainty> {
    crate::operations::evaluate("polygon-center", None, || {
        Ok(polygon.try_bounds()?.as_ref().map(bounds_center))
    })
}

/// Round a native XY pair for display. Reject the whole pair if either
/// coordinate lacks a finite projection. Distinct points can round together.
pub(super) fn report_point(point: &[Scalar; 2]) -> Result<[f64; 2], PcbGeometryUncertainty> {
    crate::operations::evaluate("point-report-projection", None, || {
        let mut result = [0.0; 2];
        for (target, coordinate) in result.iter_mut().zip(point) {
            *target = coordinate
                .to_f64_lossy()
                .filter(|value| value.is_finite())
                .ok_or_else(|| {
                    crate::operations::failure(
                        "point-report-projection",
                        None,
                        "coordinate has no finite report value",
                    )
                })?;
        }
        Ok(result)
    })
}

/// Project the bounding-box center for a finding. Only an empty polygon
/// yields `None`. Bounds and finite projection failures remain distinct errors.
pub(super) fn polygon_report_center(
    polygon: &crate::geometry::Polygon<f64>,
) -> Result<Option<[f64; 2]>, PcbGeometryUncertainty> {
    polygon_center_scalar(polygon)?
        .as_ref()
        .map(report_point)
        .transpose()
}

/// Horizontal and vertical extent in that order, absent for an empty
/// region. Propagate unavailable bounds. The two extents need not be
/// comparable to each other for a per-axis threshold decision.
pub(super) fn axis_spans(
    region: &PcbRegion,
) -> Result<Option<[Scalar; 2]>, PcbGeometryUncertainty> {
    Ok(region
        .try_native_bounds()?
        .map(|b| [&b[2] - &b[0], &b[3] - &b[1]]))
}

/// Select only pads without a net. Both native spans must lie in
/// [0.5, 2.5] and each must be at least three quarters of the other.
/// An empty box is ineligible. A single proved exclusion suffices
/// even after a failed comparison. Otherwise propagate uncertainty.
pub(super) fn likely_fiducial(
    feature: &crate::kicad::CopperFeature,
) -> Result<bool, PcbGeometryUncertainty> {
    if feature.kind != crate::kicad::CopperKind::Pad || feature.net.is_some() {
        return Ok(false);
    }
    let Some([width, height]) = axis_spans(&feature.region)? else {
        return Ok(false);
    };
    let half = crate::scalar::scalar("0.5");
    let maximum = crate::scalar::scalar("2.5");
    let ratio = crate::scalar::scalar("0.75");
    // Equivalent to min >= 0.5, max <= 2.5, min/max >= 0.75 without
    // requiring an otherwise irrelevant width/height ordering or division.
    let bounds = [
        (width.clone(), half.clone()),
        (height.clone(), half),
        (maximum.clone(), width.clone()),
        (maximum, height.clone()),
        (width.clone(), &height * &ratio),
        (height, width * ratio),
    ];
    any_match(bounds, |(left, right)| {
        Ok(crate::scalar::try_compare(&left, &right)?.is_lt())
    })
    .map(|excluded| !excluded)
}

/// Return the two axis-aligned spans in ascending order, retaining ties.
/// Use the validated region bounds across all components. Empty geometry
/// has no spans. Unresolved extent or ordering queries propagate to the caller.
pub(super) fn bounding_dimensions(
    region: &PcbRegion,
) -> Result<Option<(Scalar, Scalar)>, PcbGeometryUncertainty> {
    crate::operations::evaluate(
        "region-dimensions",
        region.metadata().as_ref().map(|m| m.name.as_str()),
        || {
            let Some([width, height]) = axis_spans(region)? else {
                return Ok(None);
            };
            Ok(Some(
                if super::distance::compare_metrics(&width, &height)?.is_le() {
                    (width, height)
                } else {
                    (height, width)
                },
            ))
        },
    )
}

/// Select the shorter axis-aligned span. Preserve emptiness and failures.
/// This proxy can overstate a local trace width or the width of a rotated pad.
pub(super) fn minimum_bounding_dimension(
    region: &PcbRegion,
) -> Result<Option<Scalar>, PcbGeometryUncertainty> {
    Ok(bounding_dimensions(region)?.map(|(minimum, _)| minimum))
}

/// Select the longer axis-aligned span. Preserve emptiness and failures.
/// Disconnected features can include the gap between components in this span.
pub(super) fn maximum_bounding_dimension(
    region: &PcbRegion,
) -> Result<Option<Scalar>, PcbGeometryUncertainty> {
    Ok(bounding_dimensions(region)?.map(|(_, maximum)| maximum))
}

/// Take the longest individual endpoint chord on a native material contour.
/// Ignore holes and return `None` when there are no such segments. The result
/// can understate arc length and never sums a routed path. When line/arc
/// recognition declines, use the longer envelope span instead. Propagate
/// errors from recognition, chord construction and comparison.
pub(super) fn segment_length_proxy(
    region: &PcbRegion,
) -> Result<Option<Scalar>, PcbGeometryUncertainty> {
    region.evaluate_native("segment-length-proxy", |native| {
        let Some(contours) = native
            .native_contours_fast_path()
            .map_err(|error| region.geometry_uncertainty("segment-length-proxy", error))?
        else {
            return maximum_bounding_dimension(region);
        };
        let mut maximum = None;
        for segment in contours
            .material_contours()
            .iter()
            .flat_map(|contour| contour.segments())
        {
            let dx = segment.end().x() - segment.start().x();
            let dy = segment.end().y() - segment.start().y();
            let length = (&dx * &dx + &dy * &dy)
                .sqrt()
                .map_err(|error| region.geometry_uncertainty("segment-length-proxy", error))?;
            if maximum.as_ref().map_or(Ok(true), |current| {
                super::distance::compare_metrics(&length, current).map(|order| order.is_gt())
            })? {
                maximum = Some(length);
            }
        }
        Ok(maximum)
    })
}

/// Stable order for borrowed geometry records. Return `None` at the
/// first unresolved comparison. Callers must discard the working order
/// on failure. A single scratch allocation serves the entire merge tree.
pub(super) fn try_sort_by<T: Copy>(
    values: &mut [T],
    compare: impl Fn(T, T) -> Option<std::cmp::Ordering> + Copy,
) -> Option<()> {
    if values.len() < 2 {
        return Some(());
    }
    let mut scratch = values.to_vec();
    merge_sort(values, &mut scratch, compare)
}

/// Merge adjacent sorted halves, taking the left record on equality.
/// Scratch must have the same length as the working slice.
fn merge_sort<T: Copy>(
    values: &mut [T],
    scratch: &mut [T],
    compare: impl Fn(T, T) -> Option<std::cmp::Ordering> + Copy,
) -> Option<()> {
    if values.len() < 2 {
        return Some(());
    }
    let mid = values.len() / 2;
    let (left, right) = values.split_at_mut(mid);
    merge_sort(left, &mut scratch[..mid], compare)?;
    merge_sort(right, &mut scratch[mid..], compare)?;
    let (mut a, mut b) = (&*left, &*right);
    for slot in scratch.iter_mut() {
        let take_left = match (a.first(), b.first()) {
            (Some(&x), Some(&y)) => compare(x, y)?.is_le(),
            _ => b.is_empty(),
        };
        let input = if take_left { &mut a } else { &mut b };
        *slot = input[0];
        *input = &input[1..];
    }
    values.copy_from_slice(scratch);
    Some(())
}
