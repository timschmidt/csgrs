//! Spherical solids from whole surfaces, polar caps and latitude bands.
//! These proofs consume validated faces and closed oriented incidence.
//! A family mismatch gives `None`. Numeric failures and unresolved required
//! predicates stop admission. Strict nesting is a separate solid check.

use crate::topology::*;

/// Determine whether increasing axial parameters traverse the reference
/// axis forward or backward. Both axes are certified unit vectors. A
/// transverse axis gives no match. Unresolved comparisons propagate.
fn axis_direction(axis: &Vector3, reference: &Vector3) -> Result<Option<Direction>, BuildError> {
    if vectors_equal(axis, reference)? {
        Ok(Some(Direction::Forward))
    } else if vectors_equal(axis, &-reference.clone())? {
        Ok(Some(Direction::Reversed))
    } else {
        Ok(None)
    }
}

impl CertifiedSphericalCapFace {
    /// Exchange the poles and negate latitude in the opposite frame.
    /// The retained image, radius and material orientation stay fixed.
    fn reversed_poles(mut self) -> Self {
        self.axis = -self.axis;
        self.latitude = -self.latitude;
        self.upper = !self.upper;
        self
    }

    /// Align the pole selection with another cap or a cylindrical wall.
    /// A transverse axis gives no match. Numeric errors propagate.
    pub(super) fn in_axis(self, axis: &Vector3) -> Result<Option<Self>, BuildError> {
        Ok(match axis_direction(&self.axis, axis)? {
            Some(Direction::Forward) => Some(self),
            Some(Direction::Reversed) => Some(self.reversed_poles()),
            None => None,
        })
    }
}

/// How the two polar regions meet in a closed shell.
enum PolarJoin {
    /// Distinct intersecting spheres share one latitude circle.
    CommonRim,
    /// Opposite ends of one sphere meet a coaxial cylindrical wall.
    CylinderWall,
}

/// A connected spherical strip in the first face's polar frame.
/// Every constituent wire has already passed the full-turn check.
struct SphericalBand {
    /// Center shared by every participating spherical support.
    center: Point3,
    /// Pole of the reference chart, independent of longitude phase.
    axis: Vector3,
    /// Positive radius common to all the charts.
    radius: Real,
    /// Lower rim in reference latitude, strictly above the south pole.
    lower_latitude: Real,
    /// Upper rim in reference latitude, strictly below the north pole.
    upper_latitude: Real,
}

/// Insert one validated interval in increasing order of its lower
/// latitude. Reversing poles negates and exchanges the bounds.
/// Refused storage or an undecided ordering aborts the proof.
fn insert_band(
    bands: &mut Vec<(Real, Real)>,
    lower: Real,
    upper: Real,
    direction: Direction,
) -> Result<(), BuildError> {
    let (lower, upper) = match direction {
        Direction::Forward => (lower, upper),
        Direction::Reversed => (-upper, -lower),
    };
    let mut insertion = bands.len();
    while insertion > 0
        && decided_model_order(compare_reals(
            &lower,
            &bands[insertion - 1].0,
            crate::STRICT_PREDICATES,
        ))? == std::cmp::Ordering::Less
    {
        insertion -= 1;
    }
    crate::reservation::reserve_geometry_slot(bands)?;
    bands.insert(insertion, (lower, upper));
    Ok(())
}

/// Sorted positive-width intervals meet exactly once at each interior
/// rim. Reject a gap or overlap, and propagate undecided equality.
fn bands_are_contiguous(bands: &[(Real, Real)]) -> Result<bool, BuildError> {
    for pair in bands.windows(2) {
        if !real_values_equal(&pair[0].1, &pair[1].0)? {
            return Ok(false);
        }
    }
    Ok(true)
}

impl ArenaModelBuilder {
    /// Require the requested orientation on every full-turn band.
    /// Align each face with the first chart, sort its interval and check
    /// the interior rims before using just the two exterior limits.
    /// A single band needs no auxiliary storage. Insertion of n intervals
    /// can take quadratic work and uses linear temporary storage.
    fn spherical_band(
        &self,
        faces: impl Iterator<Item = FaceId>,
        orientation: Orientation,
    ) -> Result<Option<SphericalBand>, BuildError> {
        let mut faces = faces.peekable();
        let Some(&first) = faces.peek() else {
            return Ok(None);
        };
        let reference = self.face_ref(first)?.surface;
        let mut bands = Vec::new();
        while let Some(id) = faces.next() {
            let face = self.face_ref(id)?;
            if face.orientation != orientation {
                return Ok(None);
            }
            let (Some(lower), [upper]) = (face.outer(), face.inner()) else {
                return Ok(None);
            };
            let Some(direction) = self.spherical_chart_direction(face.surface, reference)? else {
                return Ok(None);
            };
            let (lo, _) = self.spherical_trim_coordinates(lower)?;
            let (hi, _) = self.spherical_trim_coordinates(*upper)?;
            if bands.is_empty() && faces.peek().is_none() {
                return self.band_in_chart(reference, lo, hi);
            }
            insert_band(&mut bands, lo, hi, direction)?;
        }
        if !bands_are_contiguous(&bands)? {
            return Ok(None);
        }
        let (lower, _) = &bands[0];
        let (_, upper) = bands.last().expect("nonempty band list");
        self.band_in_chart(reference, lower.clone(), upper.clone())
    }

    /// Bind proved exterior latitudes to the chart used for ordering.
    fn band_in_chart(
        &self,
        reference: SurfaceId,
        lower_latitude: Real,
        upper_latitude: Real,
    ) -> Result<Option<SphericalBand>, BuildError> {
        let SurfaceExactData::Sphere {
            center,
            axis,
            radius,
            ..
        } = self.surface_ref(reference)?.exact_data()
        else {
            return Ok(None);
        };
        Ok(Some(SphericalBand {
            center,
            axis,
            radius,
            lower_latitude,
            upper_latitude,
        }))
    }

    /// Recover the full polar region from one cap and any adjacent
    /// bands with the same material orientation. The opposite end of the
    /// band chain supplies the exterior rim.
    /// Require the same sphere, compatible poles and exact contact with
    /// the cap before moving its latitude to that exterior rim.
    pub(super) fn spherical_cap_region(
        &self,
        faces: &[FaceId],
    ) -> Result<Option<CertifiedSphericalCapFace>, BuildError> {
        if let [only] = faces {
            return self.certified_spherical_cap_face(*only);
        }
        let mut cap_id = None;
        for id in faces {
            if self.face_ref(*id)?.inner().is_empty() && cap_id.replace(*id).is_some() {
                return Ok(None);
            }
        }
        let Some(id) = cap_id else { return Ok(None) };
        let Some(cap) = self.certified_spherical_cap_face(id)? else {
            return Ok(None);
        };
        let Some(band) = self.spherical_band(
            faces.iter().copied().filter(|other| *other != id),
            cap.orientation,
        )?
        else {
            return Ok(None);
        };
        if !points_equal(&band.center, &cap.center)?
            || !real_values_equal(&band.radius, &cap.radius)?
        {
            return Ok(None);
        }
        let Some(mut cap) = cap.in_axis(&band.axis)? else {
            return Ok(None);
        };
        let (joint, rim) = if cap.upper {
            (band.upper_latitude, band.lower_latitude)
        } else {
            (band.lower_latitude, band.upper_latitude)
        };
        if !real_values_equal(&cap.latitude, &joint)? {
            return Ok(None);
        }
        cap.latitude = rim;
        Ok(Some(cap))
    }

    /// Require a hole-free spherical face bounded by one complete
    /// latitude circuit. Increasing longitude keeps the upper pole on a
    /// forward face, and reversal exchanges the poles. Closed UV polygons
    /// remain ordinary trims even when their first edge follows a latitude.
    pub(in crate::topology) fn certified_spherical_cap_face(
        &self,
        face_id: FaceId,
    ) -> Result<Option<CertifiedSphericalCapFace>, BuildError> {
        let face = self.face_ref(face_id)?;
        let Some(outer) = face.outer() else {
            return Ok(None);
        };
        if !face.inner().is_empty() {
            return Ok(None);
        }
        let SurfaceExactData::Sphere {
            center,
            axis,
            radius,
            ..
        } = self.surface_ref(face.surface)?.exact_data()
        else {
            return Ok(None);
        };
        // A spherical face can also carry a closed chart polygon. Its
        // first edge alone does not establish a full latitude circuit.
        let (latitude, direction) = match self.validate_spherical_trim(outer) {
            Ok(trim) => trim,
            Err(BuildError::UnsupportedSphericalTrim(_)) => return Ok(None),
            Err(error) => return Err(error),
        };
        let increasing = direction == std::cmp::Ordering::Greater;
        let upper = match face.orientation {
            Orientation::Forward => increasing,
            Orientation::Reversed => !increasing,
        };
        Ok(Some(CertifiedSphericalCapFace {
            center,
            axis,
            radius,
            latitude,
            upper,
            orientation: face.orientation,
        }))
    }

    /// Separate two caps and their bands before testing the exterior rims.
    /// At a common rim the supports differ, so a band can belong to only
    /// one sphere. On a cylinder both caps have the same support, but the
    /// entire lower group lies below the equator and the upper group above.
    /// Use the lower wire to assign a candidate. Adjacency, orientation
    /// and both wall heights still have to pass the exact checks.
    ///
    /// Reserve one checked ID slot per face. Each cap proof can require
    /// a further linear interval table and quadratic ordering work.
    fn subdivided_cap_pair(
        &self,
        faces: &[FaceId],
        join: PolarJoin,
    ) -> Result<Option<(CertifiedSphericalCapFace, CertifiedSphericalCapFace)>, BuildError> {
        let mut caps = [None; 2];
        let mut count = 0;
        for &id in faces {
            let face = self.face_ref(id)?;
            if self.surface_ref(face.surface)?.kind() != SurfaceKind::Sphere {
                return Ok(None);
            }
            match face.inner() {
                [] if count < 2 => {
                    caps[count] = Some(id);
                    count += 1;
                }
                [_] => {}
                _ => return Ok(None),
            }
        }
        let [Some(a), Some(b)] = caps else {
            return Ok(None);
        };
        let reference = self.face_ref(a)?.surface;
        let first_is_upper = match join {
            PolarJoin::CommonRim => {
                if self
                    .spherical_chart_direction(self.face_ref(b)?.surface, reference)?
                    .is_some()
                {
                    return Ok(None);
                }
                None
            }
            PolarJoin::CylinderWall => {
                let Some(cap) = self.certified_spherical_cap_face(a)? else {
                    return Ok(None);
                };
                Some(cap.upper)
            }
        };
        let mut groups = crate::reservation::copy_slice(faces)?;
        let mut split = 0;
        for (i, &id) in faces.iter().enumerate() {
            let first = if id == a || id == b {
                id == a
            } else {
                let face = self.face_ref(id)?;
                let direction = self.spherical_chart_direction(face.surface, reference)?;
                if let Some(upper) = first_is_upper {
                    let (Some(direction), Some(wire)) = (direction, face.outer()) else {
                        return Ok(None);
                    };
                    let (latitude, _) = self.spherical_trim_coordinates(wire)?;
                    let side = decided_model_order(compare_reals(
                        &latitude,
                        &Real::zero(),
                        crate::STRICT_PREDICATES,
                    ))?;
                    if side == std::cmp::Ordering::Equal {
                        return Ok(None);
                    }
                    let in_reference = match direction {
                        Direction::Forward => side,
                        Direction::Reversed => side.reverse(),
                    };
                    (in_reference == std::cmp::Ordering::Greater) == upper
                } else {
                    direction.is_some()
                }
            };
            if first {
                groups.swap(i, split);
                split += 1;
            }
        }
        let (left, right) = groups.split_at(split);
        let Some(first) = self.spherical_cap_region(left)? else {
            return Ok(None);
        };
        let Some(second) = self.spherical_cap_region(right)? else {
            return Ok(None);
        };
        match join {
            PolarJoin::CommonRim => Ok(Some((first, second))),
            PolarJoin::CylinderWall
                if first.orientation == Orientation::Forward
                    && second.orientation == Orientation::Forward =>
            {
                Self::opposite_caps(first, second)
            }
            PolarJoin::CylinderWall => Ok(None),
        }
    }

    /// Check two polar regions joined along the common rim of strictly
    /// intersecting spheres, including subdivisions of either region.
    /// Each selected pole's membership in the other ball identifies
    /// a lens, union or oriented difference. For a difference store the
    /// outward sphere first regardless of the supplied face order.
    pub(in crate::topology) fn certified_sphere_pair_shell(
        &self,
        shell: ShellId,
    ) -> Result<Option<CertifiedSpherePairShell>, BuildError> {
        let faces = &self.shell_ref(shell)?.faces;
        let (first, second) = match faces.as_slice() {
            [a, b] => {
                let Some(first) = self.certified_spherical_cap_face(*a)? else {
                    return Ok(None);
                };
                let Some(second) = self.certified_spherical_cap_face(*b)? else {
                    return Ok(None);
                };
                (first, second)
            }
            [_, _, _, ..] => {
                let Some(pair) = self.subdivided_cap_pair(faces, PolarJoin::CommonRim)? else {
                    return Ok(None);
                };
                pair
            }
            _ => return Ok(None),
        };
        let displacement = &second.center - &first.center;
        let distance_squared = displacement.norm_squared();
        if decided_model_order(compare_reals(
            &distance_squared,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != std::cmp::Ordering::Greater
        {
            return Ok(None);
        }
        let radius_sum = &first.radius + &second.radius;
        let radius_difference = (&first.radius - &second.radius).abs();
        if decided_model_order(compare_reals(
            &distance_squared,
            &(&radius_sum * &radius_sum),
            crate::STRICT_PREDICATES,
        ))? != std::cmp::Ordering::Less
            || decided_model_order(compare_reals(
                &distance_squared,
                &(&radius_difference * &radius_difference),
                crate::STRICT_PREDICATES,
            ))? != std::cmp::Ordering::Greater
        {
            return Ok(None);
        }
        let first_pole = if first.upper {
            first.center.clone() + first.axis.clone() * &first.radius
        } else {
            first.center.clone() - first.axis.clone() * &first.radius
        };
        let second_pole = if second.upper {
            second.center.clone() + second.axis.clone() * &second.radius
        } else {
            second.center.clone() - second.axis.clone() * &second.radius
        };
        let first_inside_second = decided_model_order(compare_reals(
            &(&first_pole - &second.center).norm_squared(),
            &(&second.radius * &second.radius),
            crate::STRICT_PREDICATES,
        ))? == std::cmp::Ordering::Less;
        let second_inside_first = decided_model_order(compare_reals(
            &(&second_pole - &first.center).norm_squared(),
            &(&first.radius * &first.radius),
            crate::STRICT_PREDICATES,
        ))? == std::cmp::Ordering::Less;

        match (first.orientation, second.orientation) {
            (Orientation::Forward, Orientation::Forward)
                if first_inside_second == second_inside_first =>
            {
                Ok(Some(CertifiedSpherePairShell {
                    first_center: first.center,
                    first_radius: first.radius,
                    second_center: second.center,
                    second_radius: second.radius,
                    kind: if first_inside_second {
                        CertifiedSpherePairKind::Intersection
                    } else {
                        CertifiedSpherePairKind::Union
                    },
                }))
            }
            (Orientation::Forward, Orientation::Reversed)
                if !first_inside_second && second_inside_first =>
            {
                Ok(Some(CertifiedSpherePairShell {
                    first_center: first.center,
                    first_radius: first.radius,
                    second_center: second.center,
                    second_radius: second.radius,
                    kind: CertifiedSpherePairKind::Difference,
                }))
            }
            (Orientation::Reversed, Orientation::Forward)
                if first_inside_second && !second_inside_first =>
            {
                Ok(Some(CertifiedSpherePairShell {
                    first_center: second.center,
                    first_radius: second.radius,
                    second_center: first.center,
                    second_radius: first.radius,
                    kind: CertifiedSpherePairKind::Difference,
                }))
            }
            _ => Ok(None),
        }
    }

    /// Collect a whole outward sphere with reversed spherical cavities or
    /// one strictly contained cylindrical cavity. The solid builder checks
    /// spherical nesting and pairwise separation separately. With no voids
    /// also try the axial and cylindrical clipping certificates.
    pub(in crate::topology) fn certified_sphere_solid(
        &self,
        solid: &Solid,
    ) -> Result<Option<CertifiedSphereShell>, BuildError> {
        if let Some((center, radius)) =
            self.certified_oriented_sphere_shell(solid.outer, Orientation::Forward)?
        {
            let mut voids = crate::reservation::reserved_geometry_buffer(solid.voids.len())?;
            for shell in &solid.voids {
                if let Some((void_center, void_radius)) =
                    self.certified_oriented_sphere_shell(*shell, Orientation::Reversed)?
                {
                    voids.push(CertifiedSphereVoid::Sphere {
                        center: void_center,
                        radius: void_radius,
                    });
                    continue;
                }
                if solid.voids.len() != 1 {
                    return Ok(None);
                }
                let Some(cylinder) =
                    self.certified_oriented_cylinder_shell(*shell, Orientation::Reversed)?
                else {
                    return Ok(None);
                };
                if !self.sphere_strictly_contains_cylinder(&center, &radius, &cylinder)? {
                    return Ok(None);
                }
                voids.push(CertifiedSphereVoid::cylinder(
                    CertifiedSphereCylinderVoid {
                        origin: cylinder.origin,
                        axis: cylinder.axis,
                        radius: cylinder.radius,
                        v_min: cylinder.v_min,
                        v_max: cylinder.v_max,
                    },
                )?);
            }
            return Ok(Some(CertifiedSphereShell {
                center,
                radius,
                voids,
                region: CertifiedSphereRegion::Whole,
            }));
        }
        if !solid.voids.is_empty() {
            return Ok(None);
        }
        self.certified_sphere_segment_shell(solid.outer)
    }

    /// Check strict clearance of both farthest rim points from the sphere
    /// boundary via the analytic profiles. Decline cut cylinders and contact.
    pub(in crate::topology) fn sphere_strictly_contains_cylinder(
        &self,
        sphere_center: &Point3,
        sphere_radius: &Real,
        cylinder: &CertifiedCylinderShell,
    ) -> Result<bool, BuildError> {
        if cylinder.sphere_subtraction.is_some() {
            return Ok(false);
        }
        CertifiedSphereProfile {
            center: sphere_center.clone(),
            radius: sphere_radius.clone(),
        }
        .strictly_contains_cylinder(&CertifiedCylinderProfile {
            origin: cylinder.origin.clone(),
            axis: cylinder.axis.clone(),
            radius: cylinder.radius.clone(),
            v_min: cylinder.v_min.clone(),
            v_max: cylinder.v_max.clone(),
        })
        .map_err(BuildError::from)
    }

    /// Require strict clearance from both caps and the radial wall of an
    /// intact cylinder. Decline a cylinder already cut by a sphere.
    pub(in crate::topology) fn cylinder_strictly_contains_sphere(
        &self,
        cylinder: &CertifiedCylinderShell,
        sphere_center: &Point3,
        sphere_radius: &Real,
    ) -> Result<bool, BuildError> {
        if cylinder.sphere_subtraction.is_some() {
            return Ok(false);
        }
        CertifiedCylinderProfile {
            origin: cylinder.origin.clone(),
            axis: cylinder.axis.clone(),
            radius: cylinder.radius.clone(),
            v_min: cylinder.v_min.clone(),
            v_max: cylinder.v_max.clone(),
        }
        .strictly_contains_sphere(&CertifiedSphereProfile {
            center: sphere_center.clone(),
            radius: sphere_radius.clone(),
        })
        .map_err(BuildError::from)
    }

    /// Dispatch coaxial cylindrical trims by the presence of planes.
    /// Without cylinder walls, require a connected band between
    /// two planar disks or a polar region closed by one disk. Both
    /// may be subdivided by further complete latitude circuits.
    /// The returned axial limits are relative to the sphere center.
    pub(in crate::topology) fn certified_sphere_segment_shell(
        &self,
        shell: ShellId,
    ) -> Result<Option<CertifiedSphereShell>, BuildError> {
        let faces = &self.shell_ref(shell)?.faces;
        let mut sphere_faces = Vec::new();
        let mut cylinder_faces = Vec::new();
        let mut planar_faces = 0_usize;
        for face_id in faces {
            match self.surface_ref(self.face_ref(*face_id)?.surface)?.kind() {
                SurfaceKind::Plane => planar_faces += 1,
                SurfaceKind::Sphere => {
                    crate::reservation::push_geometry(&mut sphere_faces, *face_id)?
                }
                SurfaceKind::Cylinder => {
                    crate::reservation::push_geometry(&mut cylinder_faces, *face_id)?
                }
                _ => return Ok(None),
            }
        }
        if !cylinder_faces.is_empty() {
            if planar_faces == 0 {
                return self.certified_sphere_cylinder_shell(&sphere_faces, &cylinder_faces);
            }
            if let Some(certificate) =
                self.certified_sphere_cylinder_union_shell(faces, &sphere_faces, &cylinder_faces)?
            {
                return Ok(Some(certificate));
            }
            return self.certified_sphere_cylinder_capped_shell(
                faces,
                &sphere_faces,
                &cylinder_faces,
            );
        }
        if sphere_faces.is_empty() {
            return Ok(None);
        }
        if sphere_faces
            .iter()
            .all(|id| !self.faces[id.index()].inner().is_empty())
        {
            return self.certified_sphere_band_shell(shell, &sphere_faces);
        }
        let Some(cap) = self.spherical_cap_region(&sphere_faces)? else {
            return Ok(None);
        };
        if cap.orientation != Orientation::Forward {
            return Ok(None);
        }
        let cap_groups = self.planar_face_groups(faces)?;
        if cap_groups.len() != 1 {
            return Ok(None);
        }
        let height = &cap.radius * cap.latitude.clone().sin();
        let expected_center = cap.center.clone() + cap.axis.clone() * &height;
        let expected_radius = &cap.radius * cap.latitude.clone().cos();
        let Some(boundaries) = self.cap_boundary_use_loops(faces, &cap_groups[0])? else {
            return Ok(None);
        };
        if boundaries.len() != 1 {
            return Ok(None);
        }
        let mut sweep = Real::zero();
        for edge_use_id in &boundaries[0] {
            let edge = self.edge_ref(self.edge_use_ref(*edge_use_id)?.edge)?;
            let Curve3ExactData::EllipseArc(circle) = self.curve_ref(edge.curve)?.exact_data()
            else {
                return Ok(None);
            };
            if !circle.circle
                || !points_equal(&circle.center, &expected_center)?
                || !real_values_equal(&circle.x_radius, &expected_radius)?
                || !real_values_equal(&circle.y_radius, &expected_radius)?
            {
                return Ok(None);
            }
            sweep += edge.domain.represented_end()? - edge.domain.represented_start()?;
        }
        if !real_values_equal(&sweep, &Real::tau())? {
            return Ok(None);
        }

        let expected_outward = if cap.upper {
            std::cmp::Ordering::Less
        } else {
            std::cmp::Ordering::Greater
        };
        for index in &cap_groups[0] {
            let face = self.face_ref(faces[*index])?;
            let SurfaceExactData::Plane { origin, u, v } =
                self.surface_ref(face.surface)?.exact_data()
            else {
                return Ok(None);
            };
            let normal = u.cross(&v);
            if decided_model_order(compare_reals(
                &normal.cross(&cap.axis).norm_squared(),
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? != std::cmp::Ordering::Equal
                || !real_values_equal(&(origin - &cap.center).dot(&cap.axis), &height)?
            {
                return Ok(None);
            }
            let oriented = match face.orientation {
                Orientation::Forward => normal.dot(&cap.axis),
                Orientation::Reversed => -normal.dot(&cap.axis),
            };
            if decided_model_order(compare_reals(
                &oriented,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? != expected_outward
            {
                return Ok(None);
            }
        }
        Ok(Some(CertifiedSphereShell {
            center: cap.center,
            radius: cap.radius.clone(),
            voids: Vec::new(),
            region: CertifiedSphereRegion::Axial(CertifiedSphereAxialClip {
                axis: cap.axis,
                min: if cap.upper {
                    height.clone()
                } else {
                    -cap.radius.clone()
                },
                max: if cap.upper { cap.radius } else { height },
            }),
        }))
    }

    /// Match the two ordered latitudes of a forward spherical band
    /// to two planar disk groups. Their normals must point out of
    /// the retained slab at its lower and upper heights respectively.
    pub(in crate::topology) fn certified_sphere_band_shell(
        &self,
        shell: ShellId,
        sphere_faces: &[FaceId],
    ) -> Result<Option<CertifiedSphereShell>, BuildError> {
        let faces = &self.shell_ref(shell)?.faces;
        let Some(SphericalBand {
            center,
            axis,
            radius,
            lower_latitude,
            upper_latitude,
        }) = self.spherical_band(sphere_faces.iter().copied(), Orientation::Forward)?
        else {
            return Ok(None);
        };
        let expected_min = &radius * lower_latitude.sin();
        let expected_max = &radius * upper_latitude.sin();
        let cap_groups = self.planar_face_groups(faces)?;
        if cap_groups.len() != 2 {
            return Ok(None);
        }
        let mut caps = crate::reservation::reserved_geometry_buffer(2)?;
        for group in &cap_groups {
            let Some(cap) =
                self.certified_sphere_planar_cap_group(faces, group, &center, &axis, &radius)?
            else {
                return Ok(None);
            };
            caps.push(cap);
        }
        if decided_model_order(compare_reals(
            &caps[0].0,
            &caps[1].0,
            crate::STRICT_PREDICATES,
        ))? == std::cmp::Ordering::Greater
        {
            caps.swap(0, 1);
        }
        if !real_values_equal(&caps[0].0, &expected_min)?
            || !real_values_equal(&caps[1].0, &expected_max)?
            || caps[0].1 != std::cmp::Ordering::Less
            || caps[1].1 != std::cmp::Ordering::Greater
        {
            return Ok(None);
        }
        Ok(Some(CertifiedSphereShell {
            center,
            radius,
            voids: Vec::new(),
            region: CertifiedSphereRegion::Axial(CertifiedSphereAxialClip {
                axis,
                min: expected_min,
                max: expected_max,
            }),
        }))
    }

    /// Recover a disk's axial height from its boundary center and
    /// require a full turn of radius `sqrt(r² − height²)`. Every plane
    /// must have that height and the same oriented axial sign. An
    /// invalid square root propagates as a numeric error.
    pub(in crate::topology) fn certified_sphere_planar_cap_group(
        &self,
        faces: &[FaceId],
        group: &[usize],
        center: &Point3,
        axis: &Vector3,
        radius: &Real,
    ) -> Result<Option<(Real, std::cmp::Ordering)>, BuildError> {
        let Some(boundaries) = self.cap_boundary_use_loops(faces, group)? else {
            return Ok(None);
        };
        if boundaries.len() != 1 {
            return Ok(None);
        }
        let first_use = *boundaries[0].first().ok_or(BuildError::EmptyWire)?;
        let first_edge = self.edge_ref(self.edge_use_ref(first_use)?.edge)?;
        let Curve3ExactData::EllipseArc(first_circle) =
            self.curve_ref(first_edge.curve)?.exact_data()
        else {
            return Ok(None);
        };
        if !first_circle.circle {
            return Ok(None);
        }
        let height = (&first_circle.center - center).dot(axis);
        let expected_center = center.clone() + axis.clone() * &height;
        let expected_radius = (radius * radius - &height * &height)
            .sqrt()
            .map_err(GeometryError::Numeric)?;
        if !points_equal(&first_circle.center, &expected_center)? {
            return Ok(None);
        }
        let mut sweep = Real::zero();
        for edge_use_id in &boundaries[0] {
            let edge = self.edge_ref(self.edge_use_ref(*edge_use_id)?.edge)?;
            let Curve3ExactData::EllipseArc(circle) = self.curve_ref(edge.curve)?.exact_data()
            else {
                return Ok(None);
            };
            if !circle.circle
                || !points_equal(&circle.center, &expected_center)?
                || !real_values_equal(&circle.x_radius, &expected_radius)?
                || !real_values_equal(&circle.y_radius, &expected_radius)?
            {
                return Ok(None);
            }
            sweep += edge.domain.represented_end()? - edge.domain.represented_start()?;
        }
        if !real_values_equal(&sweep, &Real::tau())? {
            return Ok(None);
        }
        let mut outward = None;
        for index in group {
            let face = self.face_ref(faces[*index])?;
            let SurfaceExactData::Plane { origin, u, v } =
                self.surface_ref(face.surface)?.exact_data()
            else {
                return Ok(None);
            };
            let normal = u.cross(&v);
            if decided_model_order(compare_reals(
                &normal.cross(axis).norm_squared(),
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? != std::cmp::Ordering::Equal
                || !real_values_equal(&(origin - center).dot(axis), &height)?
            {
                return Ok(None);
            }
            let oriented = match face.orientation {
                Orientation::Forward => normal.dot(axis),
                Orientation::Reversed => -normal.dot(axis),
            };
            let direction = decided_model_order(compare_reals(
                &oriented,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))?;
            if direction == std::cmp::Ordering::Equal
                || outward.is_some_and(|expected| expected != direction)
            {
                return Ok(None);
            }
            outward = Some(direction);
        }
        Ok(outward.map(|outward| (height, outward)))
    }

    /// Check two caps of one sphere in the first cap's polar frame.
    /// They must retain opposite poles. Closed incidence supplies the
    /// common rim for a whole sphere. A cylindrical wall instead needs
    /// separate checks on both latitudes and their intersection radii.
    fn paired_spherical_caps(
        &self,
        first_id: FaceId,
        second_id: FaceId,
        orientation: Orientation,
    ) -> Result<Option<(CertifiedSphericalCapFace, CertifiedSphericalCapFace)>, BuildError> {
        for id in [first_id, second_id] {
            let face = self.face_ref(id)?;
            if face.orientation != orientation
                || self.surface_ref(face.surface)?.kind() != SurfaceKind::Sphere
            {
                return Ok(None);
            }
        }
        let Some(first) = self.certified_spherical_cap_face(first_id)? else {
            return Ok(None);
        };
        let Some(second) = self.certified_spherical_cap_face(second_id)? else {
            return Ok(None);
        };
        Self::opposite_caps(first, second)
    }

    /// Express both regions in the first frame and require opposite
    /// poles on a single sphere. The caller checks material orientation.
    fn opposite_caps(
        first: CertifiedSphericalCapFace,
        second: CertifiedSphericalCapFace,
    ) -> Result<Option<(CertifiedSphericalCapFace, CertifiedSphericalCapFace)>, BuildError> {
        if !points_equal(&first.center, &second.center)? {
            return Ok(None);
        }
        let Some(second) = second.in_axis(&first.axis)? else {
            return Ok(None);
        };
        if first.upper == second.upper || !real_values_equal(&first.radius, &second.radius)? {
            return Ok(None);
        }
        Ok(Some((first, second)))
    }

    /// Recognize coaxial radial clipping without planar ends. Two
    /// opposite polar regions plus an outward wall retain the inner cylinder.
    /// A band, possibly subdivided, with a reversed wall retains the material outside it.
    /// Require symmetric nonzero intersection heights and a complete
    /// wall between them with the exact latitude radius.
    pub(in crate::topology) fn certified_sphere_cylinder_shell(
        &self,
        sphere_faces: &[FaceId],
        cylinder_faces: &[FaceId],
    ) -> Result<Option<CertifiedSphereShell>, BuildError> {
        let (
            center,
            axis,
            radius,
            lower_latitude,
            upper_latitude,
            radial_side,
            cylinder_orientation,
        ) = if sphere_faces
            .iter()
            .any(|id| self.faces[id.index()].inner().is_empty())
        {
            let pair = match sphere_faces {
                [a, b] => self.paired_spherical_caps(*a, *b, Orientation::Forward)?,
                [_, _, _, ..] => self.subdivided_cap_pair(sphere_faces, PolarJoin::CylinderWall)?,
                _ => None,
            };
            let Some((first, second)) = pair else {
                return Ok(None);
            };
            let (lower, upper) = if first.upper {
                (second, first)
            } else {
                (first, second)
            };
            (
                lower.center,
                lower.axis,
                lower.radius,
                lower.latitude,
                upper.latitude,
                CertifiedSphereRadialSide::Inside,
                Orientation::Forward,
            )
        } else {
            let Some(SphericalBand {
                center,
                axis,
                radius,
                lower_latitude,
                upper_latitude,
            }) = self.spherical_band(sphere_faces.iter().copied(), Orientation::Forward)?
            else {
                return Ok(None);
            };
            (
                center,
                axis,
                radius,
                lower_latitude,
                upper_latitude,
                CertifiedSphereRadialSide::Outside,
                Orientation::Reversed,
            )
        };
        let Some(cylinder) =
            self.certified_cylinder_side_faces(None, cylinder_faces, cylinder_orientation)?
        else {
            return Ok(None);
        };
        // The two latitudes must have equal and opposite heights below.
        // Reversing the common axis therefore preserves the whole interval.
        if axis_direction(&axis, &cylinder.axis)?.is_none()
            || decided_model_order(compare_reals(
                &cylinder.radius,
                &radius,
                crate::STRICT_PREDICATES,
            ))? != std::cmp::Ordering::Less
        {
            return Ok(None);
        }
        let center_offset = &center - &cylinder.origin;
        let center_parameter = center_offset.dot(&cylinder.axis);
        let radial_offset = center_offset - cylinder.axis.clone() * &center_parameter;
        if decided_model_order(compare_reals(
            &radial_offset.norm_squared(),
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != std::cmp::Ordering::Equal
        {
            return Ok(None);
        }
        let lower_height = &radius * lower_latitude.clone().sin();
        let upper_height = &radius * upper_latitude.clone().sin();
        if decided_model_order(compare_reals(
            &lower_height,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != std::cmp::Ordering::Less
            || decided_model_order(compare_reals(
                &upper_height,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? != std::cmp::Ordering::Greater
            || !real_values_equal(&lower_height, &-upper_height.clone())?
            || !real_values_equal(&(&radius * lower_latitude.clone().cos()), &cylinder.radius)?
            || !real_values_equal(&(&radius * upper_latitude.clone().cos()), &cylinder.radius)?
            || !real_values_equal(&cylinder.v_min, &(&center_parameter + &lower_height))?
            || !real_values_equal(&cylinder.v_max, &(&center_parameter + &upper_height))?
        {
            return Ok(None);
        }
        Ok(Some(CertifiedSphereShell {
            center,
            radius,
            voids: Vec::new(),
            region: CertifiedSphereRegion::Radial(CertifiedSphereRadialClip {
                axis: cylinder.axis,
                radius: cylinder.radius,
                side: radial_side,
            }),
        }))
    }

    /// Check a central spherical band between two disjoint outward
    /// cylinder walls in a common reference chart. The sphere's two
    /// latitudes are symmetric about its center, so either axial direction
    /// gives the same pair of heights. Each wall must run from
    /// its intersection latitude past the corresponding pole to an
    /// outward disk. Store the full interval for union classification.
    pub(in crate::topology) fn certified_sphere_cylinder_union_shell(
        &self,
        faces: &[FaceId],
        sphere_faces: &[FaceId],
        cylinder_faces: &[FaceId],
    ) -> Result<Option<CertifiedSphereShell>, BuildError> {
        let Some(SphericalBand {
            center,
            axis,
            radius,
            lower_latitude,
            upper_latitude,
        }) = self.spherical_band(sphere_faces.iter().copied(), Orientation::Forward)?
        else {
            return Ok(None);
        };
        let Some(first_cylinder_face) = cylinder_faces.first() else {
            return Ok(None);
        };
        let cylinder_surface_id = self.face_ref(*first_cylinder_face)?.surface;
        let SurfaceExactData::Cylinder {
            origin,
            axis: cylinder_axis,
            radius: cylinder_radius,
            ..
        } = self.surface_ref(cylinder_surface_id)?.exact_data()
        else {
            return Ok(None);
        };
        if axis_direction(&axis, &cylinder_axis)?.is_none()
            || decided_model_order(compare_reals(
                &cylinder_radius,
                &radius,
                crate::STRICT_PREDICATES,
            ))? != std::cmp::Ordering::Less
        {
            return Ok(None);
        }
        let center_offset = &center - &origin;
        let center_parameter = center_offset.dot(&cylinder_axis);
        let radial_offset = center_offset - cylinder_axis.clone() * &center_parameter;
        if decided_model_order(compare_reals(
            &radial_offset.norm_squared(),
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != std::cmp::Ordering::Equal
        {
            return Ok(None);
        }
        let lower_height = &radius * lower_latitude.clone().sin();
        let upper_height = &radius * upper_latitude.clone().sin();
        if decided_model_order(compare_reals(
            &lower_height,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != std::cmp::Ordering::Less
            || decided_model_order(compare_reals(
                &upper_height,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? != std::cmp::Ordering::Greater
            || !real_values_equal(&lower_height, &-upper_height.clone())?
            || !real_values_equal(&(&radius * lower_latitude.clone().cos()), &cylinder_radius)?
            || !real_values_equal(&(&radius * upper_latitude.clone().cos()), &cylinder_radius)?
        {
            return Ok(None);
        }
        let lower_intersection = &center_parameter + &lower_height;
        let upper_intersection = &center_parameter + &upper_height;
        let mut lower_faces = Vec::new();
        let mut upper_faces = Vec::new();
        for face in cylinder_faces {
            let Some((face_min, face_max)) =
                self.cylinder_face_v_bounds(*face, cylinder_surface_id)?
            else {
                return Ok(None);
            };
            if decided_model_order(compare_reals(
                &face_max,
                &lower_intersection,
                crate::STRICT_PREDICATES,
            ))? != std::cmp::Ordering::Greater
            {
                lower_faces.push(*face);
            } else if decided_model_order(compare_reals(
                &face_min,
                &upper_intersection,
                crate::STRICT_PREDICATES,
            ))? != std::cmp::Ordering::Less
            {
                upper_faces.push(*face);
            } else {
                return Ok(None);
            }
        }
        let Some(lower) = self.certified_cylinder_side_faces(
            Some(cylinder_surface_id),
            &lower_faces,
            Orientation::Forward,
        )?
        else {
            return Ok(None);
        };
        let Some(upper) = self.certified_cylinder_side_faces(
            Some(cylinder_surface_id),
            &upper_faces,
            Orientation::Forward,
        )?
        else {
            return Ok(None);
        };
        if !points_equal(&lower.origin, &upper.origin)?
            || !vectors_equal(&lower.axis, &upper.axis)?
            || !real_values_equal(&lower.radius, &upper.radius)?
            || !real_values_equal(&lower.v_max, &lower_intersection)?
            || !real_values_equal(&upper.v_min, &upper_intersection)?
            || decided_model_order(compare_reals(
                &(&lower.v_min - &center_parameter),
                &-radius.clone(),
                crate::STRICT_PREDICATES,
            ))? != std::cmp::Ordering::Less
            || decided_model_order(compare_reals(
                &(&upper.v_max - &center_parameter),
                &radius,
                crate::STRICT_PREDICATES,
            ))? != std::cmp::Ordering::Greater
        {
            return Ok(None);
        }
        let cap_groups = self.planar_face_groups(faces)?;
        if cap_groups.len() != 2 {
            return Ok(None);
        }
        let mut matched = [false; 2];
        for group in &cap_groups {
            let lower_match = self.certified_cylinder_cap_group(
                faces,
                group,
                &lower,
                &lower.v_min,
                std::cmp::Ordering::Less,
            )?;
            let upper_match = self.certified_cylinder_cap_group(
                faces,
                group,
                &upper,
                &upper.v_max,
                std::cmp::Ordering::Greater,
            )?;
            match (lower_match, upper_match) {
                (true, false) if !matched[0] => matched[0] = true,
                (false, true) if !matched[1] => matched[1] = true,
                _ => return Ok(None),
            }
        }
        if matched != [true, true] {
            return Ok(None);
        }
        Ok(Some(CertifiedSphereShell {
            center,
            radius,
            voids: Vec::new(),
            region: CertifiedSphereRegion::FiniteCylinder(CertifiedSphereFiniteCylinderRegion {
                origin: lower.origin,
                axis: lower.axis,
                radius: lower.radius,
                v_min: lower.v_min,
                v_max: upper.v_max,
                operation: CertifiedSphereFiniteCylinderOperation::Union,
            }),
        }))
    }

    /// Recognize a sphere with the requested orientation as one whole
    /// face, two complementary caps on the same sphere, or caps joined
    /// by bands. For the two-cap case, closed shell incidence and the
    /// validated boundary images already establish the common rim.
    pub(in crate::topology) fn certified_oriented_sphere_shell(
        &self,
        shell: ShellId,
        orientation: Orientation,
    ) -> Result<Option<(Point3, Real)>, BuildError> {
        let faces = &self.shell_ref(shell)?.faces;
        match faces.as_slice() {
            [face_id] => {
                let face = self.face_ref(*face_id)?;
                if !face.is_whole_surface() || face.orientation != orientation {
                    return Ok(None);
                }
                let SurfaceExactData::Sphere { center, radius, .. } =
                    self.surface_ref(face.surface)?.exact_data()
                else {
                    return Ok(None);
                };
                Ok(Some((center, radius)))
            }
            [first_id, second_id] => Ok(self
                .paired_spherical_caps(*first_id, *second_id, orientation)?
                .map(|(first, _)| (first.center, first.radius))),
            _ => self.certified_subdivided_sphere_shell(shell, orientation),
        }
    }

    /// Compare two validated spherical supports for latitude coverage.
    /// Return the polar direction only for an exact center and radius
    /// match. Longitude phase is immaterial for complete turns.
    fn spherical_chart_direction(
        &self,
        source: SurfaceId,
        reference: SurfaceId,
    ) -> Result<Option<Direction>, BuildError> {
        if source == reference {
            return Ok(Some(Direction::Forward));
        }
        let SurfaceExactData::Sphere {
            center,
            radius,
            axis,
            ..
        } = self.surface_ref(source)?.exact_data()
        else {
            return Ok(None);
        };
        let SurfaceExactData::Sphere {
            center: origin,
            radius: r,
            axis: pole,
            ..
        } = self.surface_ref(reference)?.exact_data()
        else {
            return Ok(None);
        };
        if !points_equal(&center, &origin)? || !real_values_equal(&radius, &r)? {
            return Ok(None);
        }
        axis_direction(&axis, &pole)
    }

    /// Require a cap at each pole and at least one band on one sphere.
    /// Measure latitudes in the first face's polar direction. Longitude
    /// phase drops out for complete turns. Opposite poles exchange and
    /// negate the band limits. Sort by lower latitude and require exact
    /// adjacency from cap to cap. Insertion can take quadratic work.
    pub(in crate::topology) fn certified_subdivided_sphere_shell(
        &self,
        shell: ShellId,
        orientation: Orientation,
    ) -> Result<Option<(Point3, Real)>, BuildError> {
        let faces = &self.shell_ref(shell)?.faces;
        let mut reference_id = None;
        let mut lower_cap = None;
        let mut upper_cap = None;
        let mut bands: Vec<(Real, Real)> = Vec::new();
        for face_id in faces {
            let face = self.face_ref(*face_id)?;
            if face.orientation != orientation
                || self.surface_ref(face.surface)?.kind() != SurfaceKind::Sphere
            {
                return Ok(None);
            }
            let reference = *reference_id.get_or_insert(face.surface);
            let Some(direction) = self.spherical_chart_direction(face.surface, reference)? else {
                return Ok(None);
            };
            if face.inner().is_empty() {
                let Some(mut cap) = self.certified_spherical_cap_face(*face_id)? else {
                    return Ok(None);
                };
                if direction == Direction::Reversed {
                    cap = cap.reversed_poles();
                }
                let slot = if cap.upper {
                    &mut upper_cap
                } else {
                    &mut lower_cap
                };
                if slot.replace(cap).is_some() {
                    return Ok(None);
                }
            } else if let [upper_wire] = face.inner() {
                let Some(lower_wire) = face.outer() else {
                    return Ok(None);
                };
                let (lower, _) = self.spherical_trim_coordinates(lower_wire)?;
                let (upper, _) = self.spherical_trim_coordinates(*upper_wire)?;
                if decided_model_order(compare_reals(&lower, &upper, crate::STRICT_PREDICATES))?
                    != std::cmp::Ordering::Less
                {
                    return Ok(None);
                }
                insert_band(&mut bands, lower, upper, direction)?;
            } else {
                return Ok(None);
            }
        }
        let (Some(lower_cap), Some(upper_cap)) = (lower_cap, upper_cap) else {
            return Ok(None);
        };
        if bands.is_empty()
            || !points_equal(&lower_cap.center, &upper_cap.center)?
            || !vectors_equal(&lower_cap.axis, &upper_cap.axis)?
            || !real_values_equal(&lower_cap.radius, &upper_cap.radius)?
            || !real_values_equal(&bands[0].0, &lower_cap.latitude)?
            || !real_values_equal(
                &bands.last().expect("nonempty sphere bands").1,
                &upper_cap.latitude,
            )?
        {
            return Ok(None);
        }
        if !bands_are_contiguous(&bands)? {
            return Ok(None);
        }
        Ok(Some((lower_cap.center, lower_cap.radius)))
    }
}

/// A closed UV rectangle on the unit sphere has a latitude along its
/// first edge but covers only one eighth of the northern hemisphere.
/// Rotating the first use must never turn it into a polar cap.
#[test]
fn spherical_rectangle_is_not_a_cap() {
    let quarter = (Real::pi() / Real::from(2)).unwrap();
    let latitude = (Real::pi() / Real::from(6)).unwrap();
    let corners = [
        CurvePoint2::new(Real::zero(), Real::zero()),
        CurvePoint2::new(quarter.clone(), Real::zero()),
        CurvePoint2::new(quarter.clone(), latitude.clone()),
        CurvePoint2::new(Real::zero(), latitude.clone()),
    ];
    let parallel = |v: Real| {
        Curve3::circle_arc(
            Point3::origin() + Vector3::z() * v.clone().sin(),
            Vector3::x(),
            Vector3::y(),
            v.cos(),
            Real::zero(),
            quarter.clone(),
        )
        .unwrap()
    };
    let meridian = |direction| {
        Curve3::circle_arc(
            Point3::origin(),
            direction,
            Vector3::z(),
            Real::one(),
            Real::zero(),
            latitude.clone(),
        )
        .unwrap()
    };
    let arcs = [
        parallel(Real::zero()),
        meridian(Vector3::y()),
        parallel(latitude.clone()).reversed().unwrap(),
        meridian(Vector3::x()).reversed().unwrap(),
    ];
    for first in 0..4 {
        let mut builder = ArenaModelBuilder::new();
        let sphere = builder
            .surface(
                Surface::sphere(
                    Point3::origin(),
                    Vector3::x(),
                    Vector3::y(),
                    Vector3::z(),
                    Real::one(),
                )
                .unwrap(),
            )
            .unwrap();
        let vertices = arcs
            .iter()
            .map(|curve| builder.vertex(curve.start().unwrap().into()).unwrap())
            .collect::<Vec<_>>();
        let mut uses = Vec::new();
        for (i, curve) in arcs.iter().enumerate() {
            let j = (i + 1) % 4;
            let id = builder.curve(curve.clone()).unwrap();
            let edge = builder
                .edge(vertices[i], vertices[j], id, curve.domain().clone())
                .unwrap();
            let line = LineSeg2::try_new(corners[i].clone(), corners[j].clone()).unwrap();
            let pcurve = builder
                .pcurve(Pcurve::new(Curve2::try_from(line).unwrap()))
                .unwrap();
            let scale = if i % 2 == 0 {
                quarter.clone()
            } else {
                latitude.clone()
            };
            uses.push(
                builder
                    .edge_use(
                        edge,
                        Direction::Forward,
                        pcurve,
                        ParameterCorrespondence::affine(scale, Real::zero()).unwrap(),
                    )
                    .unwrap(),
            );
        }
        uses.rotate_left(first);
        let wire = builder.wire(uses).unwrap();
        let face = builder
            .face(sphere, Orientation::Forward, wire, vec![])
            .unwrap();
        assert!(
            builder
                .certified_spherical_cap_face(face)
                .unwrap()
                .is_none()
        );
        builder.shell(vec![face]).unwrap();
        let model = builder.finish().unwrap();
        crate::boolean_kernel::seam_tests::assert_spherical_rectangle(&model, face);
        assert_eq!(
            model.face_area(face).unwrap(),
            (Real::pi() / Real::from(4)).unwrap()
        );
    }
}

/// A refused interval cannot hide a gap or alter a prior sheet.
/// Opposite poles send [0, 1] to [−1, 0] in the reference chart.
#[test]
fn latitude_band_order_and_retry() {
    let mut intervals = Vec::new();
    let denied = crate::reservation::with_refused_reservation::<(Real, Real), _>(0, || {
        insert_band(&mut intervals, 0.into(), 1.into(), Direction::Forward)
    });
    assert_eq!(
        denied,
        Err(BuildError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        )))
    );
    assert!(intervals.is_empty());
    insert_band(&mut intervals, 0.into(), 1.into(), Direction::Forward).unwrap();
    insert_band(&mut intervals, 0.into(), 1.into(), Direction::Reversed).unwrap();
    assert_eq!(intervals, [((-1).into(), 0.into()), (0.into(), 1.into())]);
    assert!(bands_are_contiguous(&intervals).unwrap());
    let tiny = (Real::one() / Real::from(1_000_000_000_000i64)).unwrap();
    for edge in [tiny.clone(), -tiny] {
        intervals[0].1 = edge;
        assert!(!bands_are_contiguous(&intervals).unwrap());
    }
}

/// Refusing the face partition must leave a cut lens available for retry.
/// Neither a wrong material orientation nor a third support may be absorbed
/// into one of its two spherical regions.
#[test]
fn subdivided_polar_group_retry() {
    let (lens, _) = crate::construction::sphere_pair_boolean(
        Point3::origin(),
        5.into(),
        Point3::new(0.into(), 0.into(), 6.into()),
        5.into(),
        CertifiedSpherePairKind::Intersection,
    )
    .unwrap();
    let (id, face) = lens.faces().next().unwrap();
    let plane = Surface::plane(
        Point3::new(0.into(), 0.into(), 4.into()),
        Vector3::x(),
        Vector3::y(),
    )
    .unwrap();
    let crate::SurfaceSurfaceIntersection::Curve(trace) = lens
        .surface(face.surface)
        .unwrap()
        .intersect_surface(&plane)
        .unwrap()
    else {
        panic!("expected a full latitude");
    };
    let (cut, _) = lens
        .split_face_by_surface_curve(id, &trace, SurfaceIntersectionOperand::First)
        .unwrap();
    let mut builder = ArenaModelBuilder::new();
    cut.append_to_builder(&mut builder).unwrap();
    let (shell, _) = cut.shells().next().unwrap();
    let denied = crate::reservation::with_refused_layout::<FaceId, _>(Some(3), 0, || {
        builder.certified_sphere_pair_shell(shell)
    });
    assert!(matches!(
        denied,
        Err(BuildError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        )))
    ));
    let index = builder
        .faces
        .iter()
        .position(|f| !f.inner().is_empty())
        .unwrap();
    let support = builder.faces[index].surface;
    let rejected = |b: &ArenaModelBuilder| b.certified_sphere_pair_shell(shell).unwrap().is_none();
    builder.faces[index].orientation = Orientation::Reversed;
    assert!(rejected(&builder));
    builder.faces[index].orientation = Orientation::Forward;
    builder.faces[index].surface = builder
        .surface(
            Surface::sphere(
                Point3::new(0.into(), 0.into(), 7.into()),
                Vector3::x(),
                Vector3::y(),
                Vector3::z(),
                5.into(),
            )
            .unwrap(),
        )
        .unwrap();
    assert!(rejected(&builder));
    builder.faces[index].surface = support;
    let proof = builder.certified_sphere_pair_shell(shell).unwrap().unwrap();
    assert!(matches!(proof.kind, CertifiedSpherePairKind::Intersection));
}
