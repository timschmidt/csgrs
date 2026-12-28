//! Native filled-region conversion helpers.
//!
//! Checks retain exact Hypercurve topology while parsers use local finite
//! coordinate views only until promotion at this boundary.

use hypercurve::{Aabb2, Contour2, CurveRegion2, Point2};
use std::sync::Arc;

use super::{MultiPolygon, Polygon};
use crate::operations::{buffer, failure, reserve};
use crate::{ConstructionFailure, LayerMetadata, PcbGeometryUncertainty, PcbRegion};

/// Retain the polygon's native fill, optional label and finite authored view.
/// Checked queries propagate the same failures as [`polygons_to_profile`].
pub fn polygon_to_profile(polygon: Polygon<f64>, metadata: Option<LayerMetadata>) -> PcbRegion {
    polygons_to_profile(vec![polygon], metadata)
}

/// Form the regularized union of the native polygon fills under STRICT.
/// An empty collection gives empty material. Repeated or covered inputs
/// can share the original native boundary. Contiguous rectangles with a
/// common span can merge before arrangement. Finite authored report
/// polygons retain their input order and multiplicity. An absent or
/// nonfinite drawing blocks a requested report while the original native
/// profiles remain available to geometry checks.
/// Source or budget failures are retained by the returned owner; its checked
/// queries report that failure. Retry failed construction with the source
/// polygons in a fresh budget. Finite rings remain report-only views.
pub fn polygons_to_profile(
    polygons: Vec<Polygon<f64>>,
    metadata: Option<LayerMetadata>,
) -> PcbRegion {
    let had_non_finite_input = polygons.iter().any(Polygon::has_non_finite_coordinates);
    let source = metadata.as_ref().map(|m| m.name.as_str());
    let construction = crate::operations::evaluate("profile-aggregation", source, || {
        let region = aggregate_exact_regions(&polygons, source)?;
        Ok((region, exact_input_polygon_bounds(&polygons)))
    });
    // Retain source occurrences even when a drawing failed. Reprojecting
    // their union can erase both the failure and the profile identity.
    let finite_projection = Some(MultiPolygon(polygons));
    match construction {
        Ok((region, exact_bounds)) => PcbRegion::new_with_exact_bounds_and_projection(
            region,
            metadata,
            exact_bounds,
            had_non_finite_input,
            finite_projection,
        ),
        Err(error) => {
            let mut failed = PcbRegion::new_with_exact_bounds_and_projection(
                Arc::new(CurveRegion2::empty()),
                metadata,
                None,
                had_non_finite_input,
                finite_projection,
            );
            failed.exact_construction_error = Some(Arc::new(ConstructionFailure {
                detail: error.to_string(),
                cause: error.cause,
            }));
            failed
        }
    }
}

/// Combine checked PCB owners without requiring a finite report projection.
/// All selected sources are validated before empty or singleton identities.
/// Native owner and flattened report lists reject reservation failures.
/// The underlying arrangement still performs its own allocations.
pub(crate) fn regions_to_profile(
    regions: &[&PcbRegion],
    metadata: Option<LayerMetadata>,
) -> Result<PcbRegion, PcbGeometryUncertainty> {
    let source = metadata.as_ref().map(|m| m.name.as_str());
    let native = crate::operations::evaluate("profile-aggregation", source, || {
        let mut owners = crate::operations::buffer(regions.len(), "profile-aggregation", source)?;
        for region in regions {
            region.ensure_exact_geometry("profile-aggregation")?;
            owners.push(region.region.clone());
        }
        aggregate_native_regions(&owners, source)
    })?;
    PcbRegion::new_aggregate(native, metadata, regions)
}

/// Validate every polygon before using empty or identity laws. A native
/// handoff alone leaves the topology policy to its caller.
fn aggregate_exact_regions(
    polygons: &[Polygon<f64>],
    source: Option<&str>,
) -> Result<Arc<CurveRegion2>, PcbGeometryUncertainty> {
    let mut regions = buffer(polygons.len(), "profile-aggregation", source)?;
    for polygon in polygons {
        polygon
            .try_exact_region()
            .map_err(|error| failure("profile-aggregation", source, error))?
            .regularized_region()
            .map_err(|error| failure("profile-aggregation", source, error))?;
        regions.push(polygon.shared_exact_region());
    }
    aggregate_native_regions(&regions, source)
}

/// Test both extrema of a certified outer envelope against a closed box.
/// An unavailable comparison cannot establish containment.
fn encloses(outer: &Aabb2, inner: &Aabb2) -> bool {
    outer.contains_point(inner.min()) == Ok(true) && outer.contains_point(inner.max()) == Ok(true)
}

/// Look for a single rectangular input covering the entire union. Any
/// such input contains every other rectangle, so one pass can select a
/// candidate. Then require certified enclosures of all other nonempty
/// inputs, including arc interiors and any retained algebraic extrema.
/// Decline on missing evidence and keep the ordinary union available.
fn covering_rectangle(regions: &[Arc<CurveRegion2>]) -> Option<Arc<CurveRegion2>> {
    let mut candidate = None;
    for region in regions {
        if let Some(bounds) = super::axis_aligned_rectangle(region)
            && candidate
                .as_ref()
                .is_none_or(|(_, previous)| encloses(&bounds, previous))
        {
            candidate = Some((region, bounds));
        }
    }
    let (owner, bounds) = candidate?;
    for region in regions {
        if !Arc::ptr_eq(region, owner)
            && !region.is_empty()
            && !encloses(&bounds, &region.bounds().ok()??)
        {
            return None;
        }
    }
    Some(owner.clone())
}

/// Reduce consecutive rectangular fills before arranging their contours.
/// Equal spans on one axis and closed overlap on the other prove that
/// the union is their box. Structural equality is sufficient here, since
/// missing a merge only retains an extra contour. Each successful merge
/// pops one entry, allowing complete rows to combine in the same pass.
/// Keep untouched contours and decline the shortcut for mixed inputs or
/// failed construction. The caller checks the shared work budget.
/// Failure to reserve the run or output table blocks the operation.
fn compact_rectangles(
    regions: &[Arc<CurveRegion2>],
    source: Option<&str>,
) -> Result<Option<Vec<Contour2>>, PcbGeometryUncertainty> {
    let mut runs: Vec<(Aabb2, Option<&CurveRegion2>)> = Vec::new();
    let mut merged = false;
    for region in regions.iter().filter(|region| !region.is_empty()) {
        let Some(mut current) = super::axis_aligned_rectangle(region) else {
            return Ok(None);
        };
        let mut original = Some(region.as_ref());
        while let Some((last, _)) = runs.last() {
            let same_x = last.min_x() == current.min_x() && last.max_x() == current.max_x();
            let same_y = last.min_y() == current.min_y() && last.max_y() == current.max_y();
            if !(same_x || same_y) || last.overlaps(&current) != Ok(true) {
                break;
            }
            let hypercurve::Classification::Decided(bounds) = last.union(&current) else {
                break;
            };
            runs.pop();
            current = bounds;
            original = None;
            merged = true;
        }
        reserve(&mut runs, 1, "profile-aggregation", source)?;
        runs.push((current, original));
    }
    if !merged {
        return Ok(None);
    }
    let mut contours = buffer(runs.len(), "profile-aggregation", source)?;
    for (bounds, original) in runs {
        let contour = if let Some(region) = original {
            region
                .native_contours_fast_path()
                .ok()
                .flatten()
                .and_then(|native| native.material_contours().first().cloned())
        } else {
            super::rectangle::rectangle_contour([
                bounds.min().clone(),
                Point2::new(bounds.max_x().clone(), bounds.min_y().clone()),
                bounds.max().clone(),
                Point2::new(bounds.min_x().clone(), bounds.max_y().clone()),
            ])
            .ok()
        };
        let Some(contour) = contour else {
            return Ok(None);
        };
        contours.push(contour);
    }
    Ok(Some(contours))
}

/// Union already validated owners under STRICT. Reuse a unique nonempty
/// source or a proved covering rectangle without rebuilding its boundary.
/// Combine aligned rectangular runs when possible. Regularize the
/// remaining native line/arc contours in one arrangement,
/// or reduce the original owners when any carrier lacks that specialization.
/// Authored occurrences are retained separately by the report wrapper.
/// Check outer table growth. Individual contour copies and the native
/// arrangement still allocate independently.
fn aggregate_native_regions(
    regions: &[Arc<CurveRegion2>],
    source: Option<&str>,
) -> Result<Arc<CurveRegion2>, PcbGeometryUncertainty> {
    let mut nonempty = regions.iter().filter(|region| !region.is_empty());
    let Some(first) = nonempty.next() else {
        return Ok(Arc::new(CurveRegion2::empty()));
    };
    if nonempty.all(|other| Arc::ptr_eq(first, other)) {
        return Ok(first.clone());
    }
    if let Some(cover) = covering_rectangle(regions) {
        return Ok(cover);
    }
    if let Some(material) = compact_rectangles(regions, source)? {
        return CurveRegion2::try_from_native_material_contours(material)
            .map(Arc::new)
            .map_err(|error| failure("profile-aggregation", source, error));
    }
    let mut material = Vec::new();
    let mut holes = Vec::new();
    for region in regions {
        let Some(native) = region
            .native_contours_fast_path()
            .map_err(|error| failure("profile-aggregation", source, error))?
        else {
            // The line/arc adapter is only a bulk fast path. Other supported
            // carriers stay native and use the kernel's regularized union.
            return union_native_regions(regions)
                .map_err(|error| failure("profile-aggregation", source, error));
        };
        reserve(
            &mut material,
            native.material_contours().len(),
            "profile-aggregation",
            source,
        )?;
        material.extend(native.material_contours().iter().cloned());
        reserve(
            &mut holes,
            native.hole_contours().len(),
            "profile-aggregation",
            source,
        )?;
        holes.extend(native.hole_contours().iter().cloned());
    }
    if material.is_empty() && holes.is_empty() {
        return Ok(Arc::new(CurveRegion2::empty()));
    }
    CurveRegion2::try_from_native_contours(material, holes)
        .map(Arc::new)
        .map_err(|error| failure("profile-aggregation", source, error))
}

/// Recursively union a nonempty slice in source order with logarithmic
/// recursion depth. Propagate the first failed subtree or Boolean.
fn union_native_regions(
    regions: &[Arc<CurveRegion2>],
) -> hypercurve::ExactCurveResult<Arc<CurveRegion2>> {
    if let [region] = regions {
        return Ok(region.clone());
    }
    let (left, right) = regions.split_at(regions.len() / 2);
    let left = union_native_regions(left)?;
    let right = union_native_regions(right)?;
    left.boolean_region(&right, hypercurve::BooleanOp::Union)
        .map(Arc::new)
}

/// Combine certified envelopes of nonempty inputs. Return no shortcut
/// for empty material, uncertain extrema or work denial. The enclosing
/// aggregation scope checks exhaustion before publishing a result.
fn exact_input_polygon_bounds(polygons: &[Polygon<f64>]) -> Option<[hyperreal::Real; 4]> {
    let bounds = hypercurve::evaluate_under(crate::PREDICATE_POLICY, || {
        let mut bounds: Option<[hyperreal::Real; 4]> = None;
        for polygon in polygons {
            polygon.exact_construction_error().is_none().then_some(())?;
            if polygon.try_exact_region().ok()?.is_empty() {
                continue;
            }
            let next = polygon.exact_bounds().ok()??;
            if let Some(bounds) = &mut bounds {
                for axis in 0..4 {
                    let order = crate::scalar::compare(&next[axis], &bounds[axis])?;
                    if (axis < 2 && order.is_lt()) || (axis >= 2 && order.is_gt()) {
                        bounds[axis] = next[axis].clone();
                    }
                }
            } else {
                bounds = Some(next.clone());
            }
        }
        bounds
    })
    .certified()
    .flatten();
    // A missing certificate disables this shortcut. Report samples can be
    // interior to a curve and cannot prove a rejection bound.
    if hypersolve::work_budget::exhaustion().is_some() {
        None
    } else {
        bounds
    }
}

/// Create an empty native filled region with layer metadata.
pub fn empty_profile(metadata: Option<LayerMetadata>) -> PcbRegion {
    PcbRegion::new(CurveRegion2::empty(), metadata)
}

/// Regressions for construction failures and regularization work.
#[cfg(test)]
mod tests {
    use super::polygon_to_profile;
    use crate::geometry::{LineString, Polygon};

    /// The panel artwork fixture must reach the arrangement with two
    /// contours. Its downstream check timer starts after construction.
    #[test]
    fn panel_artwork_collapses_rows_before_arrangement() {
        let regions = (0..1000)
            .map(|i| {
                crate::geometry::rect_polygon(
                    [
                        0.10 + (i % 50) as f64 * 0.001,
                        0.10 + (i / 50) as f64 * 0.001,
                    ],
                    [0.05, 0.05],
                    0.0,
                )
            })
            .chain([crate::geometry::rect_polygon([5.0, 5.0], [0.5, 0.5], 0.0)])
            .map(|polygon| polygon.shared_exact_region())
            .collect::<Vec<_>>();
        let contours = super::compact_rectangles(&regions, None).unwrap().unwrap();
        assert_eq!(contours.len(), 2);
        assert!(contours.iter().all(|contour| contour.segments().len() == 4));
    }

    /// Require the original short-ring error even when querying only emptiness.
    #[test]
    fn invalid_exact_polygon_is_not_silently_recast_as_empty() {
        let polygon = Polygon::new(LineString(Vec::new()), Vec::new());
        let region = polygon_to_profile(polygon, None);

        assert!(region.try_is_empty().is_err());
        assert!(
            region
                .exact_construction_error()
                .is_some_and(|error| error.detail.contains("fewer than three"))
        );
    }
}
