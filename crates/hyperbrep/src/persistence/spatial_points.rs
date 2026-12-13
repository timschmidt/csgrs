//! Checked spatial point definitions, including retained joint surface images.

use super::*;
use crate::GeometricPoint3;

/// Definition of a point used as the origin of a retained rotation or translation.
#[derive(Clone, Debug, Deserialize, Serialize)]
pub(super) enum RawSpatialPoint {
    /// A point with three represented scalars.
    Coordinates(
        /// Model-space x, y and z in order.
        [Real; 3],
    ),
    /// A source curve evaluated at its exact parameter.
    CurveImage {
        /// Inline curve definition, including its active chart.
        source: Box<RawCurve3>,
        /// Represented or selected parameter to validate against the decoded curve.
        parameter: RawParameter,
    },
    /// A source surface evaluated at a joint planar point.
    SurfaceImage(
        /// Defining surface and UV selection needed to reconstruct the image.
        Box<RawSurfacePoint>,
    ),
}

/// Surface evaluation recipe shared by spatial origins and surface-image vertices.
#[derive(Clone, Debug, Deserialize, Serialize)]
pub(super) struct RawSurfacePoint {
    /// Embedded surface definition from which to rebuild the spatial image.
    source: Box<RawSurface>,
    /// Joint UV definition or graph reference, with its selected branches.
    parameter: Box<RawPlanarPoint>,
}

impl GraphEncoder {
    /// Encode the exact surface and UV with the enclosing selection graph.
    pub(super) fn surface_point(
        &mut self,
        source: &Surface,
        parameter: &hypercurve::CurvePoint2,
    ) -> Result<RawSurfacePoint, PersistenceError> {
        Ok(RawSurfacePoint {
            source: Box::new(raw_surface(source.exact_data(), self)?),
            parameter: Box::new(self.planar_point(parameter)?),
        })
    }

    /// Write stored coordinates when available, otherwise encode the retained source and selector.
    pub(super) fn spatial_point(
        &mut self,
        point: &GeometricPoint3,
    ) -> Result<RawSpatialPoint, PersistenceError> {
        if let Some(point) = point.try_coordinates() {
            return Ok(RawSpatialPoint::Coordinates(point_array(point)));
        }
        if let Some((source, parameter)) = point.surface_source() {
            return Ok(RawSpatialPoint::SurfaceImage(Box::new(
                self.surface_point(source, parameter)?,
            )));
        }
        let (source, parameter) = point
            .curve_source()
            .ok_or(GeometryError::UnrepresentablePoint)?;
        Ok(RawSpatialPoint::CurveImage {
            source: Box::new(raw_curve3(source.exact_data(), self)?),
            parameter: self.parameter(parameter)?,
        })
    }
}

impl SelectionGraph {
    /// Rebuild the surface and its UV, then evaluate with the native domain and denominator checks.
    pub(super) fn surface_point(
        &self,
        raw: RawSurfacePoint,
    ) -> Result<GeometricPoint3, PersistenceError> {
        Ok(surface3(*raw.source, self)?.point_at(&self.planar_point(*raw.parameter)?)?)
    }

    /// Recover stored coordinates or replay a source evaluation, propagating invalid selections.
    pub(super) fn spatial_point(
        &self,
        raw: RawSpatialPoint,
    ) -> Result<GeometricPoint3, PersistenceError> {
        match raw {
            RawSpatialPoint::Coordinates(point) => Ok(point3(point).into()),
            RawSpatialPoint::CurveImage { source, parameter } => {
                Ok(curve3(*source, self)?.point_at(&self.parameter(parameter)?)?)
            }
            RawSpatialPoint::SurfaceImage(point) => self.surface_point(*point),
        }
    }
}
