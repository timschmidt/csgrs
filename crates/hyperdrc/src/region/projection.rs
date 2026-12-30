//! Checked report views and component caches over native PCB geometry.

use std::sync::Arc;

use hypercurve::CurveRegion2;

use crate::geometry::{Coord, LineString, MultiPolygon, Polygon, Rect};
use crate::operations::{buffer, collect_buffer, evaluate, failure, reserve};
use crate::{PcbGeometryUncertainty, PcbRegion, Scalar};

/// Markers have a single zero coordinate. An unsigned zero is certified
/// even with unknown sign if both endpoints round to zero. The enclosure
/// includes the exact scale, so reaching the floor alone cannot justify
/// that result. This proof says nothing about equality to exact zero.
fn report_coordinate(value: &Scalar) -> Result<f64, hyperreal::Problem> {
    /// Minimum exponent for computable basis enclosures.
    const FLOOR: i32 = -4096;
    match value.to_f64_rounded(FLOOR) {
        Ok(0.0) => Ok(0.0),
        Err(hyperreal::Problem::UnknownZero) => {
            let [lower, upper] = value
                .certified_rational_interval(FLOOR)
                .ok_or(hyperreal::Problem::Exhausted)?;
            // Rational conversion rounds directly from exact integers.
            // Binary64 equality intentionally identifies both signed zeros.
            if lower.to_f64_lossy() == Some(0.0) && upper.to_f64_lossy() == Some(0.0) {
                Ok(0.0)
            } else {
                Err(hyperreal::Problem::UnknownZero)
            }
        }
        result => result,
    }
}

/// Round a display marker inside the current strict operation. Preserve
/// the requested operation and layer on the first failed coordinate.
/// The −4096 floor limits enclosure requests, leaving total work and
/// storage uncapped. Tiny nonzero coordinates can round to zero.
pub(crate) fn report_coordinates(
    point: &[Scalar; 2],
    operation: &str,
    source: Option<&str>,
) -> Result<[f64; 2], PcbGeometryUncertainty> {
    let round = |axis: usize| {
        report_coordinate(&point[axis]).map_err(|problem| {
            let name = ["X", "Y"][axis];
            PcbGeometryUncertainty {
                operation: operation.to_owned(),
                source: source.map(str::to_owned),
                detail: format!(
                    "cannot round {name} report coordinate to a finite report value: {problem}"
                ),
                cause: Some(crate::PcbGeometryCause::ReportCoordinate { axis, problem }),
            }
        })
    };
    Ok([round(0)?, round(1)?])
}

/// Round a native XY pair for display under the shared work guard.
/// Both coordinates must round to finite binary64 with ties to even.
/// Distinct points can round together. Use the native pair for decisions.
pub(crate) fn report_point(point: &[Scalar; 2]) -> Result<[f64; 2], PcbGeometryUncertainty> {
    let operation = "point-report-projection";
    evaluate(operation, None, || {
        report_coordinates(point, operation, None)
    })
}

/// Round a completed dyadic area of projected vertices to nearest
/// binary64 with ties to even. Exact rationals need no refinement.
/// Preserve the operation and source on overflow. A tiny positive
/// area can round to zero, which individual reports may disallow.
pub(crate) fn round_drawing_area(
    area: &Scalar,
    operation: &str,
    source: Option<&str>,
) -> Result<f64, PcbGeometryUncertainty> {
    area.to_f64_rounded(0)
        .map_err(|problem| PcbGeometryUncertainty {
            cause: Some(crate::PcbGeometryCause::ReportArea(problem)),
            ..failure(operation, source, "report area is not finite")
        })
}

/// Enclose a scalar outward in binary64. Exact rationals convert directly. Other scalars require a certified rational interval at precision −64. Missing or unrepresentable bounds yield None.
pub(crate) fn finite_enclosure(value: &Scalar) -> Option<[f64; 2]> {
    if let Some(value) = value.exact_rational_ref() {
        return value.to_f64_enclosure();
    }
    let [lower, upper] = value.certified_rational_interval(-64)?;
    Some([lower.to_f64_enclosure()?[0], upper.to_f64_enclosure()?[1]])
}

/// Extract all regularized material components in a strict scope and give each a shared native owner.
pub(super) fn components(
    region: &CurveRegion2,
    source: Option<&str>,
) -> Result<Vec<Arc<CurveRegion2>>, PcbGeometryUncertainty> {
    evaluate("region-components", source, || {
        let parts = region
            .material_components()
            .map_err(|error| failure("region-components", source, error))?;
        let mut owners = crate::operations::buffer(parts.len(), "region-components", source)?;
        owners.extend(parts.into_iter().map(Arc::new));
        Ok(owners)
    })
}

/// Project each component to one finite material ring and its holes while retaining the exact component on the polygon.
pub(super) fn finite_polygons(
    components: &[Arc<CurveRegion2>],
    source: Option<&str>,
) -> Result<MultiPolygon<f64>, PcbGeometryUncertainty> {
    evaluate("report-projection", source, || {
        let mut polygons = buffer(components.len(), "report-projection", source)?;
        for component in components {
            let profiles = csgrs::curve::finite_profiles(component, csgrs::GeometryContext::STRICT)
                .and_then(csgrs::GeometryOutcome::require_certified)
                .map_err(|error| failure("report-projection", source, error))?;
            if profiles.len() != 1 {
                return Err(failure(
                    "report-projection",
                    source,
                    "a native material component must project to exactly one material profile",
                ));
            }
            for profile in profiles {
                let exterior = finite_ring(profile.material().points(), source)?;
                let mut interiors = buffer(profile.holes().len(), "report-projection", source)?;
                for hole in profile.holes() {
                    interiors.push(finite_ring(hole.points(), source)?);
                }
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
    collect_buffer(
        points.iter().map(|point| Coord {
            x: point[0],
            y: point[1],
        }),
        "report-projection",
        source,
    )
    .map(LineString)
}

/// One source profile in report order. Repeated or overlapping authored
/// profiles are independent identities. A generated leaf contributes its
/// native material components. Neither case requires finite coordinates.
#[derive(Clone, Copy)]
pub(crate) enum NativeProfile<'a> {
    /// A retained polygon owns both its exact region and its display rings.
    Retained(
        /// Use the native owner for decisions, preserving the rings for output.
        &'a Polygon<f64>,
    ),
    /// A generated component without a cached report.
    Component(
        /// Borrow the validated owner and keep any holes with the exterior.
        &'a Arc<CurveRegion2>,
    ),
}

impl NativeProfile<'_> {
    /// Share the native input for a Boolean or metric, with the caller's
    /// layer label. Construction was checked during profile enumeration.
    pub(crate) fn region(self, layer: &str) -> PcbRegion {
        let region = match self {
            Self::Retained(polygon) => polygon.shared_exact_region(),
            Self::Component(component) => Arc::clone(component),
        };
        PcbRegion::new_shared(region, Some(crate::LayerMetadata { name: layer.into() }))
    }

    /// Require the native filled integral, reusing a polygon's checked cache.
    pub(crate) fn area(self, layer: &str) -> Result<Scalar, PcbGeometryUncertainty> {
        match self {
            Self::Retained(polygon) => polygon.try_area(),
            Self::Component(_) => self.region(layer).try_area(),
        }
    }

    /// Return native extrema in min X, min Y, max X, max Y order. Only an
    /// empty profile has no bounds. Unknown extrema propagate to the caller.
    pub(crate) fn bounds(self, layer: &str) -> Result<Option<[Scalar; 4]>, PcbGeometryUncertainty> {
        match self {
            Self::Retained(polygon) => polygon.try_bounds(),
            Self::Component(_) => self.region(layer).try_native_bounds(),
        }
    }

    /// Optional outward enclosure for scheduling. Keep unknown boxes eligible.
    pub(crate) fn enclosure(self, layer: &str) -> Option<Rect<f64>> {
        match self {
            Self::Retained(polygon) => polygon.conservative_bounds(),
            Self::Component(_) => self.region(layer).conservative_bounds(),
        }
    }

    /// Copy the original rings or project just the requested component.
    /// Unrepresentable coordinates and shared work denial remain failures.
    pub(crate) fn report(self, layer: &str) -> Result<MultiPolygon<f64>, PcbGeometryUncertainty> {
        match self {
            Self::Retained(polygon) => evaluate("report-projection", Some(layer), || {
                polygon.require_report(Some(layer))?;
                let mut polygons = buffer(1, "report-projection", Some(layer))?;
                polygons.push(polygon.copy_for_report(Some(layer))?);
                Ok(MultiPolygon(polygons))
            }),
            Self::Component(component) => {
                finite_polygons(std::slice::from_ref(component), Some(layer))
            }
        }
    }
}

impl PcbRegion {
    /// Enumerate the same profiles as [`PcbRegionExt::try_to_multipolygon`]
    /// without demanding a finite report. Flattened leaves preserve source
    /// order and multiplicity. Generated components keep their original order
    /// across a successful report projection. A failed source or decomposition
    /// blocks enumeration because subsequent indices would be unreliable.
    /// Reserve space per leaf before appending any of its profiles. A
    /// refused reservation drops the list and leaves the owners retryable.
    pub(crate) fn native_profiles(&self) -> Result<Vec<NativeProfile<'_>>, PcbGeometryUncertainty> {
        let label = self.metadata().as_ref().map(|m| m.name.as_str());
        evaluate("native-profiles", label, || {
            let mut profiles = Vec::new();
            if self.finite_projection_sources.is_some() {
                self.ensure_exact_geometry("native-profiles")?;
            }
            for source in self.report_sources() {
                if let Some(polygons) = source.views.finite_projection.get() {
                    source.ensure_exact_geometry("native-profiles")?;
                    reserve(&mut profiles, polygons.0.len(), "native-profiles", label)?;
                    for polygon in &polygons.0 {
                        polygon.try_exact_region()?;
                        profiles.push(NativeProfile::Retained(polygon));
                    }
                } else {
                    let parts = source.exact_component_regions()?;
                    reserve(&mut profiles, parts.len(), "native-profiles", label)?;
                    profiles.extend(parts.iter().map(NativeProfile::Component));
                }
            }
            Ok(profiles)
        })
    }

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
    /// Return an owned report. A refused output allocation can leave a
    /// complete shared view available for retry. No partial copy escapes.
    fn try_to_multipolygon(&self) -> Result<MultiPolygon<f64>, PcbGeometryUncertainty> {
        let mut polygons = Vec::new();
        self.append_report(
            &mut polygons,
            self.metadata().as_ref().map(|m| m.name.as_str()),
        )?;
        Ok(MultiPolygon(polygons))
    }
}

impl PcbRegion {
    /// Project all leaves or components before caching. Concurrent attempts
    /// may duplicate work but use the same winning view. Append validated
    /// polygons to a private result, attributing list growth to its owner
    /// and ring copies to their source. The caller drops the list on failure.
    fn append_report(
        &self,
        output: &mut Vec<Polygon>,
        destination: Option<&str>,
    ) -> Result<(), PcbGeometryUncertainty> {
        let source = self
            .metadata()
            .as_ref()
            .map(|metadata| metadata.name.as_str());
        evaluate("report-projection", source, || {
            self.ensure_exact_geometry("report-projection")?;
            if self.views.finite_projection.get().is_none() {
                let projected = if let Some(sources) = &self.finite_projection_sources {
                    let mut polygons = Vec::new();
                    for leaf in sources.iter() {
                        leaf.append_report(&mut polygons, source)?;
                    }
                    MultiPolygon(polygons)
                } else {
                    let components = self.exact_component_regions()?;
                    finite_polygons(components, source)?
                };
                let _ = self.views.finite_projection.set(projected);
            }
            let report = self
                .views
                .finite_projection
                .get()
                .expect("successful projection initialized the cell");
            for polygon in &report.0 {
                polygon.require_report(source)?;
            }
            let count = report.0.len();
            if output.capacity() == 0 {
                *output = buffer(count, "report-projection", destination)?;
            } else {
                reserve(output, count, "report-projection", destination)?;
            }
            for polygon in &report.0 {
                output.push(polygon.copy_for_report(source)?);
            }
            Ok(())
        })
    }
}

impl PcbRegionExt for CurveRegion2 {
    /// Project the native material components afresh, propagating extraction and finite-ring failures.
    fn try_to_multipolygon(&self) -> Result<MultiPolygon<f64>, PcbGeometryUncertainty> {
        finite_polygons(&components(self, None)?, None)
    }
}
