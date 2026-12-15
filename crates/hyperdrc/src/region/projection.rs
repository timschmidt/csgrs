//! Checked report views and component caches over native PCB geometry.

use std::sync::Arc;

use hypercurve::CurveRegion2;

use crate::geometry::{Coord, LineString, MultiPolygon, Polygon, Rect};
use crate::operations::evaluate;
use crate::{PcbGeometryUncertainty, PcbRegion, Scalar};

/// Enclose a scalar outward in binary64. Exact rationals convert directly. Other scalars require a certified rational interval at precision −64. Missing or unrepresentable bounds yield None.
pub(crate) fn finite_enclosure(value: &Scalar) -> Option<[f64; 2]> {
    if let Some(value) = value.exact_rational_ref() {
        return value.to_f64_enclosure();
    }
    let [lower, upper] = value.certified_rational_interval(-64)?;
    Some([lower.to_f64_enclosure()?[0], upper.to_f64_enclosure()?[1]])
}

/// Attach the layer and operation to a projection or component diagnostic.
fn failure(
    operation: &str,
    source: Option<&str>,
    detail: impl std::fmt::Display,
) -> PcbGeometryUncertainty {
    PcbGeometryUncertainty {
        operation: operation.to_owned(),
        source: source.map(str::to_owned),
        detail: detail.to_string(),
    }
}

/// Extract all regularized material components in a strict scope and give each a shared native owner.
pub(super) fn components(
    region: &CurveRegion2,
    source: Option<&str>,
) -> Result<Vec<Arc<CurveRegion2>>, PcbGeometryUncertainty> {
    evaluate("region-components", source, || {
        region
            .material_components()
            .map(|components| components.into_iter().map(Arc::new).collect())
            .map_err(|error| failure("region-components", source, error))
    })
}

/// Project each component to one finite material ring and its holes while retaining the exact component on the polygon.
pub(super) fn finite_polygons(
    components: &[Arc<CurveRegion2>],
    source: Option<&str>,
) -> Result<MultiPolygon<f64>, PcbGeometryUncertainty> {
    evaluate("report-projection", source, || {
        let mut polygons = Vec::with_capacity(components.len());
        for component in components {
            let profiles =
                csgrs::curve::try_finite_profiles(component, csgrs::GeometryContext::STRICT)
                    .map_err(|error| failure("report-projection", source, error))?
                    .into_value();
            if profiles.len() != 1 {
                return Err(failure(
                    "report-projection",
                    source,
                    "a native material component must project to exactly one material profile",
                ));
            }
            for profile in profiles {
                let exterior = finite_ring(profile.material().points(), source)?;
                let interiors = profile
                    .holes()
                    .iter()
                    .map(|hole| finite_ring(hole.points(), source))
                    .collect::<Result<Vec<_>, _>>()?;
                polygons.push(Polygon::from_shared_exact_region(
                    component.clone(),
                    exterior,
                    interiors,
                ));
            }
        }
        Ok(MultiPolygon(polygons))
    })
}

/// Require at least four finite positions and equal closing coordinates before copying a report ring.
fn finite_ring(
    points: &[[f64; 2]],
    source: Option<&str>,
) -> Result<LineString<f64>, PcbGeometryUncertainty> {
    if points.len() < 4
        || points.first() != points.last()
        || points
            .iter()
            .flatten()
            .any(|coordinate| !coordinate.is_finite())
    {
        return Err(failure(
            "report-projection",
            source,
            "finite material/hole ring must be closed with at least three finite vertices",
        ));
    }
    Ok(LineString(
        points
            .iter()
            .map(|point| Coord {
                x: point[0],
                y: point[1],
            })
            .collect(),
    ))
}

impl PcbRegion {
    /// Check source validity before reusing retained extrema or asking the native region for its XY bounds.
    pub(crate) fn try_native_bounds(&self) -> Result<Option<[Scalar; 4]>, PcbGeometryUncertainty> {
        let source = self
            .metadata()
            .as_ref()
            .map(|metadata| metadata.name.as_str());
        evaluate("region-bounds", source, || {
            self.ensure_exact_geometry("region-bounds")?;
            if let Some(bounds) = self.exact_bounds() {
                return Ok(Some(bounds.clone()));
            }
            self.region
                .bounds()
                .map(|bounds| {
                    bounds.map(|bounds| {
                        [
                            bounds.min_x().clone(),
                            bounds.min_y().clone(),
                            bounds.max_x().clone(),
                            bounds.max_y().clone(),
                        ]
                    })
                })
                .map_err(|error| failure("region-bounds", source, error))
        })
    }

    /// Optional certified enclosure for candidate scheduling only. Missing
    /// bounds must retain candidates for the required native predicate.
    pub(crate) fn conservative_bounds(&self) -> Option<Rect<f64>> {
        let source = self
            .metadata()
            .as_ref()
            .map(|metadata| metadata.name.as_str());
        evaluate("region-bounds", source, || {
            let bounds = self.try_native_bounds()?;
            Ok(bounds.and_then(|bounds| {
                Some(Rect::new(
                    Coord {
                        x: finite_enclosure(&bounds[0])?[0],
                        y: finite_enclosure(&bounds[1])?[0],
                    },
                    Coord {
                        x: finite_enclosure(&bounds[2])?[1],
                        y: finite_enclosure(&bounds[3])?[1],
                    },
                ))
            }))
        })
        .ok()
        .flatten()
    }

    /// Retain certified component identities only after complete extraction.
    /// Failures remain retryable, and warm entries still obey the current scope.
    pub(crate) fn exact_component_regions(
        &self,
    ) -> Result<&[Arc<CurveRegion2>], PcbGeometryUncertainty> {
        let source = self
            .metadata()
            .as_ref()
            .map(|metadata| metadata.name.as_str());
        evaluate("region-components", source, || {
            self.ensure_exact_geometry("region-components")?;
            if self.views.exact_component_regions.get().is_none() {
                let value = components(&self.region, source)?;
                let _ = self.views.exact_component_regions.set(value);
            }
            Ok(self
                .views
                .exact_component_regions
                .get()
                .expect("successful component extraction initialized the cell")
                .as_slice())
        })
    }
}

/// Checked finite report views over authoritative native geometry.
///
/// Parser-owned profiles retain their authored decomposition and report sample
/// count, including deferred views of aggregated source owners; they are not a
/// claim that those authored profiles are disjoint. Failed projections do not
/// populate a successful aggregate view and can be retried in a fresh scope.
/// Without such source evidence, material components are projected separately,
/// retaining each native component as authority. Neither unavailable components
/// nor failed report coordinates may be replaced by reconstructed report rings.
pub trait PcbRegionExt {
    /// Return report polygons or retain the exact reason no report can be made.
    fn try_to_multipolygon(&self) -> Result<MultiPolygon<f64>, PcbGeometryUncertainty>;
}

impl PcbRegionExt for PcbRegion {
    /// Return an owned copy of the shared report. A cold query projects all source
    /// owners or native components before publishing. Concurrent attempts may
    /// duplicate work but read the same winning view. Errors remain local.
    fn try_to_multipolygon(&self) -> Result<MultiPolygon<f64>, PcbGeometryUncertainty> {
        let source = self
            .metadata()
            .as_ref()
            .map(|metadata| metadata.name.as_str());
        evaluate("report-projection", source, || {
            self.ensure_exact_geometry("report-projection")?;
            if self.views.finite_projection.get().is_none() {
                let projected = if let Some(sources) = &self.finite_projection_sources {
                    let mut polygons = Vec::new();
                    for source in sources.iter() {
                        polygons.extend(source.try_to_multipolygon()?.0);
                    }
                    MultiPolygon(polygons)
                } else {
                    let components = self.exact_component_regions()?;
                    finite_polygons(components, source)?
                };
                let _ = self.views.finite_projection.set(projected);
            }
            Ok(self
                .views
                .finite_projection
                .get()
                .expect("successful projection initialized the cell")
                .clone())
        })
    }
}

impl PcbRegionExt for CurveRegion2 {
    /// Project the native material components afresh, propagating extraction and finite-ring failures.
    fn try_to_multipolygon(&self) -> Result<MultiPolygon<f64>, PcbGeometryUncertainty> {
        finite_polygons(&components(self, None)?, None)
    }
}
