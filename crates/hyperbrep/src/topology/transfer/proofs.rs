//! Retain the exact proof families of a borrowed solid, including
//! secondary proofs and certified absences. Check storage for topology arrays
//! and native contour segments. A refusal drops the partial copy.
//! Scalar clones have their own storage costs.

use super::*;
use crate::GeometryResult;
use crate::reservation::copy_slice;

impl ModelData {
    /// Stage one valid source slot in family order. The destination can
    /// assign different shell IDs because proofs describe the geometry
    /// and contain no references to arena slots.
    pub(super) fn transfer_solid(
        &self,
        index: usize,
        builder: &mut ArenaModelBuilder,
        outer: ShellId,
        voids: Vec<ShellId>,
    ) -> Result<SolidId, BuildError> {
        debug_assert!(self.solid_certificates_valid[index]);
        builder.solid_with_retained_certificate(
            outer,
            voids,
            CertifiedSolid {
                cylinder: self.certified_cylinders[index].clone(),
                sphere: self.certified_spheres[index]
                    .as_ref()
                    .map(sphere)
                    .transpose()?,
                sphere_pair: self.certified_sphere_pairs[index].clone(),
                cone_frustum: self.certified_cone_frustums[index]
                    .as_ref()
                    .map(frustum)
                    .transpose()?,
                torus: self.certified_tori[index].as_ref().map(torus).transpose()?,
                revolution: self.certified_revolutions[index]
                    .as_ref()
                    .map(revolution)
                    .transpose()?,
                loft: self.certified_lofts[index].as_ref().map(loft).transpose()?,
                curve_sweep: self.certified_curve_sweeps[index]
                    .as_ref()
                    .map(sweep)
                    .transpose()?,
                prism: self.certified_prisms[index]
                    .as_ref()
                    .map(prism)
                    .transpose()?,
                axial: self.certified_axial_shells[index]
                    .as_ref()
                    .map(axial)
                    .transpose()?,
                tensor_graph: self.certified_tensor_graphs[index]
                    .as_ref()
                    .map(tensor_graph)
                    .transpose()?,
            },
        )
    }
}

/// A cylinder needs a separate frame slot in addition to the ordered
/// cavity list. Preserve clipping even when there are no cavities.
fn sphere(s: &CertifiedSphereShell) -> GeometryResult<CertifiedSphereShell> {
    Ok(CertifiedSphereShell {
        center: s.center.clone(),
        radius: s.radius.clone(),
        voids: collect_geometry(s.voids.iter().map(|v| match v {
            CertifiedSphereVoid::Sphere { .. } => Ok(v.clone()),
            CertifiedSphereVoid::Cylinder(frame) => CertifiedSphereVoid::cylinder(frame[0].clone()),
        }))?,
        region: s.region.clone(),
    })
}

/// Retain both the oriented half-spaces for classification and the
/// selected angle for integration.
fn sector(s: &CertifiedAngularSector) -> GeometryResult<CertifiedAngularSector> {
    Ok(CertifiedAngularSector {
        interior_normals: copy_slice(&s.interior_normals)?,
        sweep: s.sweep.clone(),
    })
}

/// Only a bounded angular sector owns a list of plane normals.
fn frustum(s: &CertifiedConeFrustumShell) -> GeometryResult<CertifiedConeFrustumShell> {
    use CertifiedConeFrustumRegion::*;
    Ok(CertifiedConeFrustumShell {
        apex: s.apex.clone(),
        axis: s.axis.clone(),
        semi_angle: s.semi_angle.clone(),
        v_min: s.v_min.clone(),
        v_max: s.v_max.clone(),
        region: match &s.region {
            Sector(wedge) => Sector(sector(wedge)?),
            Whole | LongitudinalHalf { .. } => s.region.clone(),
        },
    })
}

/// A sector band carries an axial interval as well as angular limits.
fn torus(s: &CertifiedTorusShell) -> GeometryResult<CertifiedTorusShell> {
    use CertifiedTorusRegion::*;
    Ok(CertifiedTorusShell {
        center: s.center.clone(),
        axis: s.axis.clone(),
        major_radius: s.major_radius.clone(),
        minor_radius: s.minor_radius.clone(),
        region: match &s.region {
            SectorBand { angular, min, max } => SectorBand {
                angular: sector(angular)?,
                min: min.clone(),
                max: max.clone(),
            },
            Whole | Axial { .. } | LongitudinalHalf { .. } => s.region.clone(),
        },
    })
}

impl CertifiedRevolutionBoundary {
    /// A native contour owns its segments. A curved profile shares its
    /// immutable path. Preserve the original planar storage diagnostic.
    pub(in crate::topology) fn copy_meridian(&self) -> GeometryResult<Self> {
        match self {
            Self::Native(profile) => {
                resolve_planar_classification(profile.try_clone()).map(Self::Native)
            }
            Self::Curved(path) => Ok(Self::Curved(path.clone())),
        }
    }
}

/// Keep the distinction between native and curved meridians for the
/// exterior and every interior component.
fn revolution(s: &CertifiedRevolutionShell) -> GeometryResult<CertifiedRevolutionShell> {
    Ok(CertifiedRevolutionShell {
        axis_origin: s.axis_origin.clone(),
        axis: s.axis.clone(),
        profile: s.profile.copy_meridian()?,
        voids: collect_geometry(
            s.voids
                .iter()
                .map(CertifiedRevolutionBoundary::copy_meridian),
        )?,
    })
}

impl CertifiedLoftShell {
    /// Preserve span order and the vertex pairing used to interpolate
    /// convex sections. A homothetic span retains its original contour.
    pub(in crate::topology) fn copy_spans(&self) -> GeometryResult<Vec<CertifiedLoftSpan>> {
        use CertifiedLoftInterpolation::*;
        collect_geometry(self.spans.iter().map(|span| {
            Ok::<_, GeometryError>(CertifiedLoftSpan {
                start: span.start.clone(),
                end: span.end.clone(),
                interpolation: match &span.interpolation {
                    Homothetic {
                        profile,
                        scale,
                        translation,
                    } => Homothetic {
                        profile: resolve_planar_classification(profile.try_clone())?,
                        scale: scale.clone(),
                        translation: translation.clone(),
                    },
                    ConvexCorresponding { lower, upper } => ConvexCorresponding {
                        lower: copy_slice(lower)?,
                        upper: copy_slice(upper)?,
                    },
                },
            })
        }))
    }
}

/// A transfer preserves both the section coordinates and the spatial frame.
fn loft(s: &CertifiedLoftShell) -> GeometryResult<CertifiedLoftShell> {
    Ok(CertifiedLoftShell {
        origin: s.origin.clone(),
        u: s.u.clone(),
        v: s.v.clone(),
        height_axis: s.height_axis.clone(),
        spans: s.copy_spans()?,
        parameter_volume: s.parameter_volume.clone(),
    })
}

impl CertifiedCurveSweepShell {
    /// Keep the holes in section order. Each contour owns its segments
    /// and retains its fill and incidence evidence.
    pub(in crate::topology) fn copy_holes(&self) -> GeometryResult<Vec<Contour2>> {
        collect_geometry(
            self.holes
                .iter()
                .map(|hole| resolve_planar_classification(hole.try_clone())),
        )
    }
}

/// Keep the moving frame and its progress proof together with the
/// ordered section contours.
fn sweep(s: &CertifiedCurveSweepShell) -> GeometryResult<CertifiedCurveSweepShell> {
    Ok(CertifiedCurveSweepShell {
        profile: resolve_planar_classification(s.profile.try_clone())?,
        holes: s.copy_holes()?,
        path: s.path.clone(),
        u_path: s.u_path.clone(),
        v_path: s.v_path.clone(),
        area_scale_integral: s.area_scale_integral.clone(),
        progress: s.progress,
    })
}

impl CertifiedPrismProfile {
    /// An explicit path profile needs a hole list. A normalized region
    /// already shares the complete boundary and its fill evidence.
    pub(in crate::topology) fn copy_profile(&self) -> GeometryResult<Self> {
        use CertifiedPrismProfile::*;
        Ok(match self {
            Paths { outer, holes, area } => Paths {
                outer: outer.clone(),
                holes: copy_slice(holes)?,
                area: area.clone(),
            },
            CurveRegion { .. } => self.clone(),
        })
    }
}

/// Copy the original frame, extrusion interval and footprint.
fn prism(s: &CertifiedPrismShell) -> GeometryResult<CertifiedPrismShell> {
    Ok(CertifiedPrismShell {
        profile: s.profile.copy_profile()?,
        origin: s.origin.clone(),
        u: s.u.clone(),
        v: s.v.clone(),
        extrusion: s.extrusion.clone(),
        parameter_min: s.parameter_min.clone(),
        parameter_max: s.parameter_max.clone(),
    })
}

/// Heights delimit consecutive bands. Publish neither array alone.
fn axial(s: &CertifiedAxialShell) -> GeometryResult<CertifiedAxialShell> {
    Ok(CertifiedAxialShell {
        origin: s.origin.clone(),
        u: s.u.clone(),
        v: s.v.clone(),
        axis: s.axis.clone(),
        heights: copy_slice(&s.heights)?,
        bands: copy_slice(&s.bands)?,
    })
}

/// Each cap has its own boundary and holes, independent of the holes
/// in the base profile. Keep the shared surface and all path evidence.
fn tensor_graph(s: &CertifiedTensorGraphShell) -> GeometryResult<CertifiedTensorGraphShell> {
    Ok(CertifiedTensorGraphShell {
        origin: s.origin.clone(),
        u: s.u.clone(),
        v: s.v.clone(),
        direction: s.direction.clone(),
        profile: s.profile.clone(),
        profile_holes: copy_slice(&s.profile_holes)?,
        top: s.top.clone(),
        caps: collect_geometry(s.caps.iter().map(|cap| {
            Ok::<_, GeometryError>(CertifiedGraphCap {
                origin: cap.origin.clone(),
                u: cap.u.clone(),
                v: cap.v.clone(),
                height: cap.height.clone(),
                boundary: cap.boundary.clone(),
                holes: copy_slice(&cap.holes)?,
            })
        }))?,
    })
}

/// Copy only the graph record for z = x² + y² above z = −1, capped
/// at z = 4. The cap excludes the radius-two disk. The base has a
/// smaller square hole. Neither list may substitute for the other.
#[cfg(test)]
#[test]
fn transfer_proof_graph_holes() {
    use crate::reservation::with_refused_reservation;
    let corners =
        |r: i32| [(-r, -r), (r, -r), (r, r), (-r, r)].map(|(x, y)| Point2::new(x.into(), y.into()));
    let (prism, id) = crate::construction::extrude_region(
        &corners(3),
        &[corners(1).to_vec()],
        (-1).into(),
        4.into(),
    )
    .unwrap();
    let CertifiedPrismProfile::Paths { outer, holes, .. } = &prism.data.certified_prisms
        [id.index()]
    .as_ref()
    .unwrap()
    .profile
    else {
        panic!("explicit square paths")
    };
    let a = CurvePoint2::from_values(2, 0);
    let b = CurvePoint2::from_values(-2, 0);
    let disk = CurvePath2::try_new(
        [(a.clone(), b.clone()), (b, a)]
            .map(|(a, b)| {
                Curve2::try_from(
                    CircularArc2::try_from_center(a, b, CurvePoint2::from_values(0, 0), true)
                        .unwrap(),
                )
                .unwrap()
            })
            .to_vec(),
    )
    .unwrap();
    let axis = [(-3, 9), (0, -9), (3, 9)];
    let top = Surface::rational_bezier(
        axis.map(|(y, yy)| {
            axis.map(|(x, xx)| Point3::new(x.into(), y.into(), (xx + yy).into()))
                .to_vec()
        })
        .to_vec(),
        vec![vec![Real::one(); 3]; 3],
    )
    .unwrap();
    let graph = CertifiedTensorGraphShell {
        origin: Point3::new(0.into(), 0.into(), (-1).into()),
        u: Vector3::x(),
        v: Vector3::y(),
        direction: Vector3::z(),
        profile: outer.clone(),
        profile_holes: holes.clone(),
        top,
        caps: vec![CertifiedGraphCap {
            origin: Point3::new(0.into(), 0.into(), 4.into()),
            u: Vector3::x(),
            v: Vector3::y(),
            height: 5.into(),
            boundary: outer.clone(),
            holes: vec![disk],
        }],
    };
    let run = || tensor_graph(&graph);
    for result in [
        with_refused_reservation::<CurvePath2, _>(0, run),
        with_refused_reservation::<CurvePath2, _>(1, run),
        with_refused_reservation::<CertifiedGraphCap, _>(0, run),
    ] {
        assert_eq!(
            result.unwrap_err(),
            GeometryError::Numeric(hyperreal::Problem::Exhausted)
        );
    }
    let copy = run().unwrap();
    assert_eq!(copy.profile_holes.len(), 1);
    assert_eq!(copy.caps.len(), 1);
    assert_eq!(copy.caps[0].holes.len(), 1);
    assert_eq!(copy.profile_holes[0].curves().len(), 4);
    assert_eq!(copy.caps[0].holes[0].curves().len(), 2);
    assert_eq!(copy.caps[0].height, Real::from(5));
    for (a, b) in [
        (&graph.profile_holes, &copy.profile_holes),
        (&graph.caps[0].holes, &copy.caps[0].holes),
    ] {
        assert!(std::ptr::eq(a[0].curves(), b[0].curves()));
    }
}
