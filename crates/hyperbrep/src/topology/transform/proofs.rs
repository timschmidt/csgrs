//! Transport solid certificates in their original local charts. A
//! metric length or unit direction requires a certified similarity.
//! Affine frames instead carry the local parameters unchanged.

use super::*;

impl CertifiedAngularSector {
    /// Transform inward half-spaces together with the stored sweep.
    /// A similarity preserves their angles, including under reflection.
    fn transformed(&self, metric: &TransformMetric<'_>) -> GeometryResult<Self> {
        Ok(Self {
            interior_normals: collect_geometry(
                self.interior_normals
                    .iter()
                    .map(|normal| metric.unit_direction(normal)),
            )?,
            sweep: self.sweep.clone(),
        })
    }
}

impl CertifiedCylinderShell {
    /// Scale both axial limits and the radius. A spherical cut retains
    /// its whole cavity or the selected side of the split cylinder.
    pub(super) fn transformed(&self, metric: &TransformMetric<'_>) -> GeometryResult<Self> {
        let transform = metric.matrix();
        Ok(Self {
            origin: transform
                .transform_point3(&self.origin)
                .map_err(GeometryError::Numeric)?,
            axis: metric.unit_direction(&self.axis)?,
            radius: metric.length(&self.radius)?,
            v_min: metric.length(&self.v_min)?,
            v_max: metric.length(&self.v_max)?,
            sphere_subtraction: self
                .sphere_subtraction
                .as_ref()
                .map(|subtraction| {
                    Ok::<_, GeometryError>(match subtraction {
                        CertifiedCylinderSphereSubtraction::Void { center, radius } => {
                            CertifiedCylinderSphereSubtraction::Void {
                                center: transform
                                    .transform_point3(center)
                                    .map_err(GeometryError::Numeric)?,
                                radius: metric.length(radius)?,
                            }
                        }
                        CertifiedCylinderSphereSubtraction::Component {
                            center,
                            radius,
                            side,
                        } => CertifiedCylinderSphereSubtraction::Component {
                            center: transform
                                .transform_point3(center)
                                .map_err(GeometryError::Numeric)?,
                            radius: metric.length(radius)?,
                            side: *side,
                        },
                    })
                })
                .transpose()?,
        })
    }
}

impl CertifiedSphereShell {
    /// Map the center and each void in shell order. Clip axes remain
    /// unit directions and all lengths require the same positive scale.
    pub(super) fn transformed(&self, metric: &TransformMetric<'_>) -> GeometryResult<Self> {
        let transform = metric.matrix();
        Ok(Self {
            center: transform
                .transform_point3(&self.center)
                .map_err(GeometryError::Numeric)?,
            radius: metric.length(&self.radius)?,
            region: match &self.region {
                CertifiedSphereRegion::Whole => CertifiedSphereRegion::Whole,
                CertifiedSphereRegion::Axial(clip) => {
                    CertifiedSphereRegion::Axial(CertifiedSphereAxialClip {
                        axis: metric.unit_direction(&clip.axis)?,
                        min: metric.length(&clip.min)?,
                        max: metric.length(&clip.max)?,
                    })
                }
                CertifiedSphereRegion::Radial(clip) => {
                    CertifiedSphereRegion::Radial(CertifiedSphereRadialClip {
                        axis: metric.unit_direction(&clip.axis)?,
                        radius: metric.length(&clip.radius)?,
                        side: clip.side,
                    })
                }
                CertifiedSphereRegion::FiniteCylinder(region) => {
                    CertifiedSphereRegion::FiniteCylinder(CertifiedSphereFiniteCylinderRegion {
                        origin: transform
                            .transform_point3(&region.origin)
                            .map_err(GeometryError::Numeric)?,
                        axis: metric.unit_direction(&region.axis)?,
                        radius: metric.length(&region.radius)?,
                        v_min: metric.length(&region.v_min)?,
                        v_max: metric.length(&region.v_max)?,
                        operation: region.operation,
                    })
                }
            },
            voids: collect_geometry(self.voids.iter().map(|void| {
                Ok::<_, GeometryError>(match void {
                    CertifiedSphereVoid::Sphere { center, radius } => CertifiedSphereVoid::Sphere {
                        center: transform
                            .transform_point3(center)
                            .map_err(GeometryError::Numeric)?,
                        radius: metric.length(radius)?,
                    },
                    CertifiedSphereVoid::Cylinder(slot) => {
                        let [cylinder] = slot.as_ref();
                        CertifiedSphereVoid::cylinder(CertifiedSphereCylinderVoid {
                            origin: transform
                                .transform_point3(&cylinder.origin)
                                .map_err(GeometryError::Numeric)?,
                            axis: metric.unit_direction(&cylinder.axis)?,
                            radius: metric.length(&cylinder.radius)?,
                            v_min: metric.length(&cylinder.v_min)?,
                            v_max: metric.length(&cylinder.v_max)?,
                        })?
                    }
                })
            }))?,
        })
    }
}

impl CertifiedSpherePairShell {
    /// Carry the ordered pair and its material operation together.
    /// Both radii use the certified similarity scale.
    pub(super) fn transformed(&self, metric: &TransformMetric<'_>) -> GeometryResult<Self> {
        let transform = metric.matrix();
        Ok(Self {
            first_center: transform
                .transform_point3(&self.first_center)
                .map_err(GeometryError::Numeric)?,
            first_radius: metric.length(&self.first_radius)?,
            second_center: transform
                .transform_point3(&self.second_center)
                .map_err(GeometryError::Numeric)?,
            second_radius: metric.length(&self.second_radius)?,
            kind: self.kind,
        })
    }
}

impl CertifiedTorusShell {
    /// Scale both radii and any retained height bounds. The transformed
    /// axis and angular half-spaces keep the selected part of the ring.
    pub(super) fn transformed(&self, metric: &TransformMetric<'_>) -> GeometryResult<Self> {
        let transform = metric.matrix();
        Ok(Self {
            center: transform
                .transform_point3(&self.center)
                .map_err(GeometryError::Numeric)?,
            axis: metric.unit_direction(&self.axis)?,
            major_radius: metric.length(&self.major_radius)?,
            minor_radius: metric.length(&self.minor_radius)?,
            region: match &self.region {
                CertifiedTorusRegion::Whole => CertifiedTorusRegion::Whole,
                CertifiedTorusRegion::Axial { min, max } => CertifiedTorusRegion::Axial {
                    min: metric.length(min)?,
                    max: metric.length(max)?,
                },
                CertifiedTorusRegion::LongitudinalHalf { interior_normal } => {
                    CertifiedTorusRegion::LongitudinalHalf {
                        interior_normal: metric.unit_direction(interior_normal)?,
                    }
                }
                CertifiedTorusRegion::SectorBand { angular, min, max } => {
                    CertifiedTorusRegion::SectorBand {
                        angular: angular.transformed(metric)?,
                        min: metric.length(min)?,
                        max: metric.length(max)?,
                    }
                }
            },
        })
    }
}

impl CertifiedRevolutionShell {
    /// Transport the axis and its origin in space. The meridian and
    /// each void use the same scale in their radial and axial plane.
    pub(super) fn transformed(&self, metric: &TransformMetric<'_>) -> GeometryResult<Self> {
        let transform = metric.matrix();
        Ok(Self {
            axis_origin: transform
                .transform_point3(&self.axis_origin)
                .map_err(GeometryError::Numeric)?,
            axis: metric.unit_direction(&self.axis)?,
            profile: scale_revolution_boundary(&self.profile, metric.scale()?)?,
            voids: collect_geometry(
                self.voids
                    .iter()
                    .map(|boundary| scale_revolution_boundary(boundary, metric.scale()?)),
            )?,
        })
    }
}

impl CertifiedTensorGraphShell {
    /// Transform the graph and every cap frame. Heights and trim paths
    /// stay in the carried frames. Reverse the graph chart on reflection.
    pub(super) fn transformed(
        &self,
        metric: &TransformMetric<'_>,
        reverses_orientation: bool,
    ) -> GeometryResult<Self> {
        let transform = metric.matrix();
        Ok(Self {
            origin: transform
                .transform_point3(&self.origin)
                .map_err(GeometryError::Numeric)?,
            u: transform.transform_direction3(&self.u),
            v: transform.transform_direction3(&self.v),
            direction: transform.transform_direction3(&self.direction),
            profile: self.profile.clone(),
            profile_holes: copy_slice(&self.profile_holes)?,
            top: self.top.transformed(metric, reverses_orientation)?,
            // Affine maps carry each cap frame; frame
            // coordinates, heights and boundaries are kept.
            caps: collect_geometry(self.caps.iter().map(|cap| {
                Ok::<_, GeometryError>(CertifiedGraphCap {
                    origin: transform
                        .transform_point3(&cap.origin)
                        .map_err(GeometryError::Numeric)?,
                    u: transform.transform_direction3(&cap.u),
                    v: transform.transform_direction3(&cap.v),
                    height: cap.height.clone(),
                    boundary: cap.boundary.clone(),
                    holes: copy_slice(&cap.holes)?,
                })
            }))?,
        })
    }
}

impl CertifiedLoftShell {
    /// Carry the section frame and height basis through the affine map.
    /// The ordered interpolation data and parameter volume stay local.
    pub(super) fn transformed(&self, transform: &Matrix4) -> GeometryResult<Self> {
        Ok(Self {
            origin: transform
                .transform_point3(&self.origin)
                .map_err(GeometryError::Numeric)?,
            u: transform.transform_direction3(&self.u),
            v: transform.transform_direction3(&self.v),
            height_axis: transform.transform_direction3(&self.height_axis),
            spans: self.copy_spans()?,
            parameter_volume: self.parameter_volume.clone(),
        })
    }
}

impl CertifiedCurveSweepShell {
    /// Transform the origin path as points and the two basis paths
    /// as vectors. Keep section membership and the progress proof.
    pub(super) fn transformed(&self, transform: &Matrix4) -> GeometryResult<Self> {
        Ok(Self {
            profile: resolve_planar_classification(self.profile.try_clone())?,
            holes: self.copy_holes()?,
            path: self.path.transformed(transform)?,
            u_path: transform_vector_curve(&self.u_path, transform)?,
            v_path: transform_vector_curve(&self.v_path, transform)?,
            area_scale_integral: self.area_scale_integral.clone(),
            progress: self.progress,
        })
    }
}

impl CertifiedConeFrustumShell {
    /// Scale the generator limits and preserve the semi-angle. A
    /// sector retains its inward normals and angular measure.
    pub(super) fn transformed(&self, metric: &TransformMetric<'_>) -> GeometryResult<Self> {
        let transform = metric.matrix();
        Ok(Self {
            apex: transform
                .transform_point3(&self.apex)
                .map_err(GeometryError::Numeric)?,
            axis: metric.unit_direction(&self.axis)?,
            semi_angle: self.semi_angle.clone(),
            v_min: metric.length(&self.v_min)?,
            v_max: metric.length(&self.v_max)?,
            region: match &self.region {
                CertifiedConeFrustumRegion::Whole => CertifiedConeFrustumRegion::Whole,
                CertifiedConeFrustumRegion::LongitudinalHalf { interior_normal } => {
                    CertifiedConeFrustumRegion::LongitudinalHalf {
                        interior_normal: metric.unit_direction(interior_normal)?,
                    }
                }
                CertifiedConeFrustumRegion::Sector(angular) => {
                    CertifiedConeFrustumRegion::Sector(angular.transformed(metric)?)
                }
            },
        })
    }
}

impl CertifiedPrismShell {
    /// Move the base point and the three frame directions. Preserve the
    /// footprint and the interval along the transported extrusion vector.
    pub(super) fn transformed(&self, transform: &Matrix4) -> GeometryResult<Self> {
        Ok(Self {
            profile: self.profile.copy_profile()?,
            origin: transform
                .transform_point3(&self.origin)
                .map_err(GeometryError::Numeric)?,
            u: transform.transform_direction3(&self.u),
            v: transform.transform_direction3(&self.v),
            extrusion: transform.transform_direction3(&self.extrusion),
            parameter_min: self.parameter_min.clone(),
            parameter_max: self.parameter_max.clone(),
        })
    }
}

impl CertifiedAxialShell {
    /// Keep the height coordinates and section bands in the transported
    /// frame. No normalization of the transformed basis is required.
    pub(super) fn transformed(&self, transform: &Matrix4) -> GeometryResult<Self> {
        Ok(Self {
            origin: transform
                .transform_point3(&self.origin)
                .map_err(GeometryError::Numeric)?,
            u: transform.transform_direction3(&self.u),
            v: transform.transform_direction3(&self.v),
            axis: transform.transform_direction3(&self.axis),
            heights: copy_slice(&self.heights)?,
            bands: copy_slice(&self.bands)?,
        })
    }
}

/// Scale radial and axial coordinates in the meridian plane by the
/// certified positive similarity factor. At unit scale, copy native
/// segments or share the immutable path. Preserve contour or path representation and propagate
/// any failure to transport the complete selected source.
fn scale_revolution_boundary(
    boundary: &CertifiedRevolutionBoundary,
    scale: &Real,
) -> Result<CertifiedRevolutionBoundary, GeometryError> {
    if scale == &Real::one() {
        return boundary.copy_meridian();
    }
    let map = hypercurve::Similarity2::try_from_real_affine(
        scale.clone(),
        Real::zero(),
        Real::zero(),
        scale.clone(),
        Real::zero(),
        Real::zero(),
    )?;
    Ok(match boundary {
        CertifiedRevolutionBoundary::Native(contour) => {
            CertifiedRevolutionBoundary::Native(contour.transform_similarity(&map)?)
        }
        CertifiedRevolutionBoundary::Curved(path) => {
            CertifiedRevolutionBoundary::Curved(path.transform_similarity(&map)?)
        }
    })
}
