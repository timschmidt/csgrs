//! Board trace junctions measured from native overlap bounds.
//!
//! A bounding-box midpoint is a heuristic junction. It can lie outside
//! the overlap, especially for multiple components. The two rays point to
//! feature anchors and can differ from the edge tangents.

use super::selected_copper_features;
use crate::checks::measurements::{bounds_center, report_point};
use crate::checks::spatial::NativeRegionSpatialIndex;
use crate::checks::{
    geometry_result_for_check, intersection_for_check, record_result, review_board,
};
use crate::geometry::finite_shape;
use crate::kicad::{BoardModel, CopperFeature, CopperKind};
use crate::projection::NativeProfile;
use crate::report::{Severity, Violation};
use crate::scalar::try_compare;
use crate::{PcbGeometryUncertainty, PcbRegion, Scalar};

/// Use the CLI rule identifier for both warnings and blocking diagnostics.
const CHECK: &str = "acid-trap-trace-junction";

/// Warn on overlapping same-net segments on the same selected layer.
/// An empty selection includes every layer. Both nets must be assigned.
///
/// Use the midpoint of the full native intersection bounds as a junction
/// estimate. The unsigned angle from there to the two segment anchors must
/// be positive and strictly below `max_angle_degrees`. A zero arm supplies
/// no angle. This estimate can miss local corners and cannot predict etching.
///
/// At least one overlap component must have native area strictly above
/// `min_area` in square millimeters. A warning includes all qualifying
/// polygons, the junction marker and both anchors in source order.
/// A failed pair contributes geometry uncertainty alongside independent
/// findings. Shared work exhaustion rejects the whole review.
pub fn trace_junction_acid_trap_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    max_angle_degrees: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    review_board(board, CHECK, |findings| {
        let segments = selected_copper_features(board, selected_layers)
            .into_iter()
            .filter(|f| f.kind == CopperKind::Segment && f.net.is_some())
            .collect::<Vec<_>>();
        let zero = Scalar::zero();
        let index = NativeRegionSpatialIndex::new(segments.iter().map(|f| &f.region), &zero);
        let mut pairs = 0;
        for (i, left) in segments.iter().enumerate() {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            for j in index.later_candidates_near(i, &zero) {
                if hypersolve::work_budget::exhaustion().is_some() {
                    break;
                }
                let right = segments[j];
                if left.layer != right.layer || left.net != right.net {
                    continue;
                }
                pairs += 1;
                let Some(overlap) = record_result(
                    findings,
                    intersection_for_check(
                        &left.region,
                        &right.region,
                        CHECK,
                        vec![left.layer.clone()],
                    ),
                ) else {
                    continue;
                };
                let report = junction_warning(left, right, &overlap, max_angle_degrees, min_area);
                if let Some(Some(warning)) =
                    geometry_result_for_check(report, CHECK, &[&left.layer], findings)
                {
                    findings.push(warning);
                }
            }
        }
        log::trace!(
            "{CHECK}: source={} segments={} buckets={} exact_pairs={pairs} violations={}",
            board.source,
            segments.len(),
            index.bucket_count(),
            findings.len()
        );
        Ok(())
    })
}

/// Compare native areas once. Delay all finite projection until the angle
/// qualifies, retaining the full overlap for the junction calculation.
fn junction_warning(
    left: &CopperFeature,
    right: &CopperFeature,
    overlap: &PcbRegion,
    limit: &Scalar,
    min_area: &Scalar,
) -> Result<Option<Violation>, PcbGeometryUncertainty> {
    let layer = left.layer.as_str();
    let mut parts = Vec::new();
    for component in overlap.exact_component_regions()? {
        let profile = NativeProfile::Component(component);
        if try_compare(&profile.area(layer)?, min_area)?.is_gt() {
            parts.push(profile);
        }
    }
    if parts.is_empty() {
        return Ok(None);
    }
    let bounds = overlap.try_native_bounds()?.ok_or_else(|| {
        crate::operations::failure(CHECK, Some(layer), "nonempty junction has no bounds")
    })?;
    let junction = bounds_center(&bounds);
    let angle = junction_angle(&left.location, &junction, &right.location)
        .map_err(|error| crate::operations::failure(CHECK, Some(layer), error))?;
    if try_compare(&angle, &Scalar::zero())?.is_le() || try_compare(&angle, limit)?.is_ge() {
        return Ok(None);
    }

    let mut shapes = Vec::new();
    for part in parts {
        for polygon in &part.report(layer)?.0 {
            shapes.push(finite_shape(polygon)?);
        }
    }
    let net = left
        .net
        .as_deref()
        .expect("selected segments have assigned nets");
    let description =
        if crate::scalar::compare(&angle, &Scalar::from(90)).is_some_and(|order| order.is_lt()) {
            "an acute"
        } else {
            "a"
        };
    Ok(Some(Violation::new(
        CHECK,
        Severity::Warning,
        vec![left.layer.clone()],
        None,
        shapes,
        vec![
            report_point(&junction)?,
            left.try_location_f64()?,
            right.try_location_f64()?,
        ],
        Some(format!(
            "same-net trace junction on {net} forms {description} {angle:#.3} degree angle below {max_angle_degrees:#.3}; review acid-trap and etch-cleanout risk",
            angle = angle.diagnostic_decimal(-256),
            max_angle_degrees = limit.diagnostic_decimal(-256),
        )),
    )))
}

/// Measure the unsigned angle in degrees with atan2 of the absolute
/// determinant and dot product. The common length scale cancels. A zero
/// arm yields atan2(0, 0), defined as zero by the scalar kernel. Propagate
/// failure to certify the quadrant instead of classifying the junction.
fn junction_angle(
    first: &[Scalar; 2],
    center: &[Scalar; 2],
    last: &[Scalar; 2],
) -> Result<Scalar, hyperreal::Problem> {
    let ax = &first[0] - &center[0];
    let ay = &first[1] - &center[1];
    let bx = &last[0] - &center[0];
    let by = &last[1] - &center[1];
    let cross = Scalar::diff_of_products(&ax, &by, &ay, &bx);
    let dot = Scalar::dot2_refs([&ax, &ay], [&bx, &by]);
    Ok(cross.abs().try_atan2(dot)?.to_degrees())
}
