//! Conversion from raw geometry into reportable violation shapes.

use super::{Coord, LineString, MultiPolygon, Polygon};
use crate::Scalar;
use crate::operations::{buffer, collect_buffer, reserve};
use crate::report::ViolationPolygon;

/// Test helper for comparing report rings. Apply a strict area cutoff to
/// the sampled outlines without checking their native regions or finiteness.
#[cfg(test)]
pub fn multipolygon_to_shapes(
    multipolygon: &MultiPolygon<f64>,
    min_area: f64,
) -> Vec<ViolationPolygon> {
    multipolygon
        .0
        .iter()
        .filter_map(|polygon| {
            let area = polygon.unsigned_area();
            (area > min_area).then(|| ViolationPolygon {
                area,
                exterior: ring_to_coordinates(polygon.exterior(), None).unwrap(),
                holes: polygon
                    .interiors()
                    .iter()
                    .map(|ring| ring_to_coordinates(ring, None).unwrap())
                    .collect(),
            })
        })
        .collect()
}

/// Convert projected polygons to report shapes while keeping the area release
/// predicate in the exact scalar domain.
///
/// The release predicate uses the authoritative native region area. The stored
/// `ViolationPolygon::area` measures the report rings in `f64` and can differ
/// from the native area, especially on coarsely sampled arcs.
/// Missing integrals, unknown thresholds, exhausted budgets, refused
/// ring or list reservations and nonfinite report output return an
/// error. Only qualifying polygons need drawing buffers.
pub fn multipolygon_to_shapes_scalar(
    multipolygon: &MultiPolygon<f64>,
    min_area: &Scalar,
) -> Result<Vec<ViolationPolygon>, crate::PcbGeometryUncertainty> {
    crate::operations::evaluate("report-area-filter", None, || {
        let mut shapes = Vec::new();
        for polygon in &multipolygon.0 {
            let area = polygon.try_area()?;
            if !crate::scalar::try_compare(&area, min_area)?.is_gt() {
                continue;
            }
            let shape = finite_shape(polygon, None)?;
            reserve(&mut shapes, 1, "report-area-filter", None)?;
            shapes.push(shape);
        }
        Ok(shapes)
    })
}

impl crate::projection::NativeProfile<'_> {
    /// Test native area before projecting this one profile. Return no shapes
    /// at equality. Keep the original report rings if present and require
    /// finite coordinates and display area. Reuse the completed decision
    /// so a generated component needs no second integral on a fresh polygon.
    pub(crate) fn shapes_above(
        self,
        layer: &str,
        minimum: &Scalar,
    ) -> Result<Vec<ViolationPolygon>, crate::PcbGeometryUncertainty> {
        crate::operations::evaluate("report-area-filter", Some(layer), || {
            if !crate::scalar::try_compare(&self.area(layer)?, minimum)?.is_gt() {
                return Ok(Vec::new());
            }
            let report = self.report(layer)?;
            let mut shapes = buffer(report.0.len(), "report-area-filter", Some(layer))?;
            for polygon in &report.0 {
                shapes.push(finite_shape(polygon, Some(layer))?);
            }
            Ok(shapes)
        })
    }
}

/// Copy rings after the caller has certified the native area gate.
/// Reject a missing exterior, non-finite coordinates or overflow in the display area.
pub(crate) fn finite_shape(
    polygon: &Polygon<f64>,
    source: Option<&str>,
) -> Result<ViolationPolygon, crate::PcbGeometryUncertainty> {
    polygon.require_report(source)?;
    let area = polygon.unsigned_area();
    if !area.is_finite() {
        return Err(crate::operations::failure(
            "report-area-filter",
            source,
            "report area is not finite",
        ));
    }
    let exterior = ring_to_coordinates(polygon.exterior(), source)?;
    let mut holes = buffer(polygon.interiors().len(), "report-area-filter", source)?;
    for ring in polygon.interiors() {
        holes.push(ring_to_coordinates(ring, source)?);
    }
    Ok(ViolationPolygon {
        area,
        exterior,
        holes,
    })
}

/// Filled-set area, including overlap regularization. Authored report profiles
/// may overlap or repeat and cannot be summed as independent material.
#[cfg(test)]
pub(crate) fn multipolygon_area_scalar(
    multipolygon: &MultiPolygon<f64>,
) -> Result<Scalar, crate::PcbGeometryUncertainty> {
    crate::operations::evaluate("profile-collection-area", None, || {
        match multipolygon.0.as_slice() {
            [] => Ok(Scalar::zero()),
            [polygon] => polygon.try_area(),
            _ => super::polygons_to_profile(multipolygon.0.clone(), None).try_area(),
        }
    })
}

/// Copy report points in traversal order, preserving any closing vertex.
/// Reserve the complete drawing before reading any points.
fn ring_to_coordinates(
    ring: &LineString<f64>,
    source: Option<&str>,
) -> Result<Vec<[f64; 2]>, crate::PcbGeometryUncertainty> {
    collect_buffer(
        ring.0.iter().map(|Coord { x, y }| [*x, *y]),
        "report-area-filter",
        source,
    )
}
