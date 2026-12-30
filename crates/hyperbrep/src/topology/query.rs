//! Certified classification and retained family queries.

use super::*;

impl CertifiedAngularSector {
    /// Test an offset against every inward half-space of the convex sector.
    /// A zero dot product lies on the boundary only if no other plane
    /// excludes the offset. Strict comparison failures propagate.
    fn classify_offset(&self, offset: &Vector3) -> Result<SolidPointLocation, QueryError> {
        let mut boundary = false;
        for normal in &self.interior_normals {
            match decided_model_order(compare_reals(
                &offset.dot(normal),
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? {
                std::cmp::Ordering::Less => return Ok(SolidPointLocation::Outside),
                std::cmp::Ordering::Equal => boundary = true,
                std::cmp::Ordering::Greater => {}
            }
        }
        Ok(if boundary {
            SolidPointLocation::Boundary
        } else {
            SolidPointLocation::Inside
        })
    }
}

impl ArenaModel {
    /// Classifies material and boundary membership using a retained solid
    /// certificate when available, including primitives, sweeps and axial shells.
    ///
    /// The planar fallback uses native planes and tensor faces with a
    /// certified affine parameterization. It tests retained pcurve trims
    /// in that same chart. Other unsupported faces return an error. Ray
    /// directions that hit an edge or vertex are discarded and retried; if
    /// every deterministic direction is degenerate, the result stays an
    /// explicit unresolved error. A refused trim buffer stops the query
    /// before any partial path can contribute a crossing.
    pub fn classify_point(
        &self,
        solid: SolidId,
        point: &Point3,
    ) -> Result<SolidPointLocation, QueryError> {
        crate::context::strict(|| {
            let solid_id = solid;
            let solid = self.solid(solid_id).ok_or(QueryError::InvalidReference {
                kind: EntityKind::Solid,
                index: solid_id.index(),
            })?;
            if let Some(cylinder) = &self.data.certified_cylinders[solid_id.index()] {
                return self.classify_point_against_cylinder(cylinder, point);
            }
            if let Some(sphere) = &self.data.certified_spheres[solid_id.index()] {
                return self.classify_point_against_sphere(sphere, point);
            }
            if let Some(pair) = &self.data.certified_sphere_pairs[solid_id.index()] {
                return self.classify_point_against_sphere_pair(pair, point);
            }
            if let Some(torus) = &self.data.certified_tori[solid_id.index()] {
                return self.classify_point_against_torus(torus, point);
            }
            if let Some(frustum) = &self.data.certified_cone_frustums[solid_id.index()] {
                return self.classify_point_against_cone_frustum(frustum, point);
            }
            if let Some(revolution) = &self.data.certified_revolutions[solid_id.index()] {
                return self.classify_point_against_revolution(revolution, point);
            }
            if let Some(loft) = &self.data.certified_lofts[solid_id.index()] {
                return self.classify_point_against_loft(loft, point);
            }
            if let Some(sweep) = &self.data.certified_curve_sweeps[solid_id.index()] {
                return self.classify_point_against_curve_sweep(sweep, point);
            }
            if let Some(prism) = &self.data.certified_prisms[solid_id.index()] {
                return self.classify_point_against_prism(prism, point);
            }
            if let Some(axial) = &self.data.certified_axial_shells[solid_id.index()] {
                return Self::classify_point_against_axial(axial, point);
            }
            if let Some(graph) = &self.data.certified_tensor_graphs[solid_id.index()] {
                return Self::classify_point_against_tensor_graph(graph, point);
            }
            for shell in std::iter::once(&solid.outer).chain(solid.voids.iter()) {
                for face in &self.shell(*shell).expect("validated shell ID").faces {
                    let signed = self.face_plane_value(*face, point)?;
                    if decided_model_order(compare_reals(
                        &signed,
                        &Real::zero(),
                        crate::STRICT_PREDICATES,
                    ))? == std::cmp::Ordering::Equal
                    {
                        match self.classify_point_on_face(*face, point)? {
                            Classification::Decided(ContourPointLocation::Inside)
                            | Classification::Decided(ContourPointLocation::Boundary) => {
                                return Ok(SolidPointLocation::Boundary);
                            }
                            Classification::Decided(ContourPointLocation::Outside) => {}
                            Classification::Uncertain(reason) => {
                                return Err(
                                    GeometryError::PlanarClassificationUnresolved(reason).into()
                                );
                            }
                        }
                    }
                }
            }

            if self.classify_point_against_shell(solid.outer, point)? == SolidPointLocation::Outside
            {
                return Ok(SolidPointLocation::Outside);
            }
            for void_shell in &solid.voids {
                if self.classify_point_against_shell(*void_shell, point)?
                    == SolidPointLocation::Inside
                {
                    return Ok(SolidPointLocation::Outside);
                }
            }
            Ok(SolidPointLocation::Inside)
        })
    }

    /// Test the finite axial and radial bounds, then exclude the interior
    /// of any certified spherical subtraction. Retain the sphere interface,
    /// cylinder wall and cap disks where they still bound material.
    pub(in crate::topology) fn classify_point_against_cylinder(
        &self,
        cylinder: &CertifiedCylinderShell,
        point: &Point3,
    ) -> Result<SolidPointLocation, QueryError> {
        let offset = point - &cylinder.origin;
        let axial = offset.dot(&cylinder.axis);
        let below = decided_model_order(compare_reals(
            &axial,
            &cylinder.v_min,
            crate::STRICT_PREDICATES,
        ))? == std::cmp::Ordering::Less;
        let above = decided_model_order(compare_reals(
            &axial,
            &cylinder.v_max,
            crate::STRICT_PREDICATES,
        ))? == std::cmp::Ordering::Greater;
        if below || above {
            return Ok(SolidPointLocation::Outside);
        }
        let radial = offset - cylinder.axis.clone() * &axial;
        let radial_squared = radial.norm_squared();
        let radius_squared = &cylinder.radius * &cylinder.radius;
        let radial_order = decided_model_order(compare_reals(
            &radial_squared,
            &radius_squared,
            crate::STRICT_PREDICATES,
        ))?;
        if radial_order == std::cmp::Ordering::Greater {
            return Ok(SolidPointLocation::Outside);
        }
        if let Some(subtraction) = &cylinder.sphere_subtraction {
            let (center, radius) = match subtraction {
                CertifiedCylinderSphereSubtraction::Void { center, radius }
                | CertifiedCylinderSphereSubtraction::Component { center, radius, .. } => {
                    (center, radius)
                }
            };
            match decided_model_order(compare_reals(
                &(point - center).norm_squared(),
                &(radius * radius),
                crate::STRICT_PREDICATES,
            ))? {
                std::cmp::Ordering::Less => return Ok(SolidPointLocation::Outside),
                std::cmp::Ordering::Equal => return Ok(SolidPointLocation::Boundary),
                std::cmp::Ordering::Greater => {}
            }
        }
        let on_cap = decided_model_order(compare_reals(
            &axial,
            &cylinder.v_min,
            crate::STRICT_PREDICATES,
        ))? == std::cmp::Ordering::Equal
            || decided_model_order(compare_reals(
                &axial,
                &cylinder.v_max,
                crate::STRICT_PREDICATES,
            ))? == std::cmp::Ordering::Equal;
        if on_cap || radial_order == std::cmp::Ordering::Equal {
            Ok(SolidPointLocation::Boundary)
        } else {
            Ok(SolidPointLocation::Inside)
        }
    }

    /// Project to nonnegative radius and signed axial distance. Classify
    /// the outer meridian before subtracting cavity interiors. Preserve
    /// each boundary and propagate unresolved profile predicates.
    pub(in crate::topology) fn classify_point_against_revolution(
        &self,
        revolution: &CertifiedRevolutionShell,
        point: &Point3,
    ) -> Result<SolidPointLocation, QueryError> {
        let offset = point - &revolution.axis_origin;
        let axial = offset.dot(&revolution.axis);
        let radial = offset - revolution.axis.clone() * &axial;
        let radius = radial
            .norm_squared()
            .sqrt()
            .map_err(GeometryError::Numeric)?;
        let profile_point = CurvePoint2::new(radius, axial);
        let location = match revolution.profile.classify_point(&profile_point)? {
            Classification::Decided(location) => location,
            Classification::Uncertain(reason) => {
                return Err(GeometryError::PlanarClassificationUnresolved(reason).into());
            }
        };
        match location {
            ContourPointLocation::Outside => return Ok(SolidPointLocation::Outside),
            ContourPointLocation::Boundary => return Ok(SolidPointLocation::Boundary),
            ContourPointLocation::Inside => {}
        }
        for void in &revolution.voids {
            match void.classify_point(&profile_point)? {
                Classification::Decided(ContourPointLocation::Inside) => {
                    return Ok(SolidPointLocation::Outside);
                }
                Classification::Decided(ContourPointLocation::Boundary) => {
                    return Ok(SolidPointLocation::Boundary);
                }
                Classification::Decided(ContourPointLocation::Outside) => {}
                Classification::Uncertain(reason) => {
                    return Err(GeometryError::PlanarClassificationUnresolved(reason).into());
                }
            }
        }
        Ok(SolidPointLocation::Inside)
    }

    /// Resolve the base footprint and its holes, then compare height with
    /// the base, graph and applicable planar caps. At an interior cap edge
    /// a disagreement between that cap and the graph identifies the joining
    /// wall. Retain one order and flags as caps accumulate. Disagreement
    /// across multiple caps or a missing top remains an explicit error.
    pub(in crate::topology) fn classify_point_against_tensor_graph(
        graph: &CertifiedTensorGraphShell,
        point: &Point3,
    ) -> Result<SolidPointLocation, QueryError> {
        let displacement = point - &graph.origin;
        let determinant = graph.u.dot(&graph.v.cross(&graph.direction));
        let coordinate = |form: Vector3| {
            (displacement.dot(&form) / &determinant).map_err(GeometryError::Numeric)
        };
        let a = coordinate(graph.v.cross(&graph.direction))?;
        let b = coordinate(graph.direction.cross(&graph.u))?;
        let c = coordinate(graph.u.cross(&graph.v))?;
        let base_point: hypercurve::CurvePoint2 = CurvePoint2::new(a.clone(), b.clone()).into();
        let classify_base = |path: &CurvePath2| -> Result<ContourPointLocation, QueryError> {
            match crate::error::classified(path.classify_point(&base_point))
                .map_err(GeometryError::from)?
            {
                Classification::Decided(location) => Ok(location),
                Classification::Uncertain(reason) => {
                    Err(GeometryError::PlanarClassificationUnresolved(reason).into())
                }
            }
        };
        // The base region is the profile minus its holes.
        let mut base = classify_base(&graph.profile)?;
        for hole in &graph.profile_holes {
            if base == ContourPointLocation::Outside {
                break;
            }
            match classify_base(hole)? {
                ContourPointLocation::Inside => base = ContourPointLocation::Outside,
                ContourPointLocation::Boundary => base = ContourPointLocation::Boundary,
                ContourPointLocation::Outside => {}
            }
        }
        if base == ContourPointLocation::Outside {
            return Ok(SolidPointLocation::Outside);
        }
        match decided_model_order(compare_reals(&c, &Real::zero(), crate::STRICT_PREDICATES))? {
            std::cmp::Ordering::Less => return Ok(SolidPointLocation::Outside),
            std::cmp::Ordering::Equal => return Ok(SolidPointLocation::Boundary),
            std::cmp::Ordering::Greater => {}
        }
        let frame = (&graph.origin, &graph.u, &graph.v, &graph.direction);
        // Every top face faces along `direction` in a closed shell whose
        // walls are parallel to it, so each vertical line over the profile
        // leaves through exactly one top face: strictly inside a cap's
        // region the cap is the top, outside every cap the tensor is. On a
        // cap boundary every adjacent top is a candidate, and only a
        // comparison that agrees with all of them is decided.
        // Keep the first order and any disagreement in constant space.
        // Finish all applicable predicates even after a disagreement so
        // a later undecided comparison or resource failure propagates.
        let mut height = None;
        let mut multiple_caps = false;
        let mut disagreement = false;
        let mut strictly_capped = false;
        for cap in &graph.caps {
            let projected = graph.origin.clone()
                + graph.u.clone() * &a
                + graph.v.clone() * &b
                + graph.direction.clone() * &cap.height;
            let offset = &projected - &cap.origin;
            let (uu, uv, vv) = (cap.u.dot(&cap.u), cap.u.dot(&cap.v), cap.v.dot(&cap.v));
            let (du, dv) = (offset.dot(&cap.u), offset.dot(&cap.v));
            let gram = &uu * &vv - &uv * &uv;
            let s = ((&vv * &du - &uv * &dv) / &gram).map_err(GeometryError::Numeric)?;
            let t = ((&uu * &dv - &uv * &du) / &gram).map_err(GeometryError::Numeric)?;
            let probe: hypercurve::CurvePoint2 = CurvePoint2::new(s, t).into();
            let classify = |path: &CurvePath2| -> Result<ContourPointLocation, QueryError> {
                match crate::error::classified(path.classify_point(&probe))
                    .map_err(GeometryError::from)?
                {
                    Classification::Decided(location) => Ok(location),
                    Classification::Uncertain(reason) => {
                        Err(GeometryError::PlanarClassificationUnresolved(reason).into())
                    }
                }
            };
            // The cap's region is its outer boundary minus its holes.
            let mut location = classify(&cap.boundary)?;
            for hole in &cap.holes {
                if location == ContourPointLocation::Outside {
                    break;
                }
                match classify(hole)? {
                    ContourPointLocation::Inside => location = ContourPointLocation::Outside,
                    ContourPointLocation::Boundary => location = ContourPointLocation::Boundary,
                    ContourPointLocation::Outside => {}
                }
            }
            if location == ContourPointLocation::Outside {
                continue;
            }
            strictly_capped |= location == ContourPointLocation::Inside;
            let order =
                decided_model_order(compare_reals(&c, &cap.height, crate::STRICT_PREDICATES))?;
            if let Some(first) = height {
                multiple_caps = true;
                disagreement |= order != first;
            } else {
                height = Some(order);
            }
        }
        let tensor = if strictly_capped {
            None
        } else {
            graph.top.tensor_graph_height_order(frame, &a, &b, &c)?
        };
        if disagreement {
            return Err(GeometryError::UnsupportedIntersection.into());
        }
        if let (Some(cap), Some(top)) = (height, tensor)
            && cap != top
        {
            // A single cap edge inside the footprint meets the tensor
            // at a wall parallel to the height direction. A probe between
            // their heights belongs to that wall.
            if base == ContourPointLocation::Inside && !multiple_caps {
                return Ok(SolidPointLocation::Boundary);
            }
            return Err(GeometryError::UnsupportedIntersection.into());
        }
        let height = height
            .or(tensor)
            .ok_or(GeometryError::UnsupportedIntersection)?;
        Ok(match (height, base) {
            (std::cmp::Ordering::Greater, _) => SolidPointLocation::Outside,
            (std::cmp::Ordering::Equal, _) | (_, ContourPointLocation::Boundary) => {
                SolidPointLocation::Boundary
            }
            _ => SolidPointLocation::Inside,
        })
    }

    /// Recover the height in the loft frame and choose the first span
    /// containing it. Invert a homothety or interpolate corresponding convex
    /// vertices. Only the two global height limits are caps. Gaps in span
    /// coverage and unresolved contour tests are errors.
    pub(in crate::topology) fn classify_point_against_loft(
        &self,
        loft: &CertifiedLoftShell,
        point: &Point3,
    ) -> Result<SolidPointLocation, QueryError> {
        let displacement = point - &loft.origin;
        let determinant = loft.signed_jacobian();
        let parameter_u = (displacement.dot(&loft.v.cross(&loft.height_axis)) / &determinant)
            .map_err(GeometryError::Numeric)?;
        let parameter_v = (loft.u.dot(&displacement.cross(&loft.height_axis)) / &determinant)
            .map_err(GeometryError::Numeric)?;
        let parameter_t = (loft.u.dot(&loft.v.cross(&displacement)) / determinant)
            .map_err(GeometryError::Numeric)?;
        let t_order_min = decided_model_order(compare_reals(
            &parameter_t,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))?;
        let t_order_max = decided_model_order(compare_reals(
            &parameter_t,
            &Real::one(),
            crate::STRICT_PREDICATES,
        ))?;
        if t_order_min == std::cmp::Ordering::Less || t_order_max == std::cmp::Ordering::Greater {
            return Ok(SolidPointLocation::Outside);
        }
        let mut selected_span = None;
        for span in &loft.spans {
            let at_or_above = decided_model_order(compare_reals(
                &parameter_t,
                &span.start,
                crate::STRICT_PREDICATES,
            ))? != std::cmp::Ordering::Less;
            let at_or_below = decided_model_order(compare_reals(
                &parameter_t,
                &span.end,
                crate::STRICT_PREDICATES,
            ))? != std::cmp::Ordering::Greater;
            if at_or_above && at_or_below {
                selected_span = Some(span);
                break;
            }
        }
        let span = selected_span.ok_or(GeometryError::InvalidParameterDomain)?;
        let span_width = &span.end - &span.start;
        let local_parameter =
            ((&parameter_t - &span.start) / span_width).map_err(GeometryError::Numeric)?;
        let profile_point = CurvePoint2::new(parameter_u, parameter_v);
        let profile_location = match &span.interpolation {
            CertifiedLoftInterpolation::Homothetic {
                profile,
                scale,
                translation,
            } => {
                let factor = Real::one() + &local_parameter * (scale - Real::one());
                let normalized = CurvePoint2::new(
                    ((profile_point.x() - &local_parameter * translation.x()) / &factor)
                        .map_err(GeometryError::Numeric)?,
                    ((profile_point.y() - &local_parameter * translation.y()) / factor)
                        .map_err(GeometryError::Numeric)?,
                );
                match crate::error::classified(profile.classify_point(&normalized))
                    .map_err(GeometryError::from)?
                {
                    Classification::Decided(location) => location,
                    Classification::Uncertain(reason) => {
                        return Err(GeometryError::PlanarClassificationUnresolved(reason).into());
                    }
                }
            }
            CertifiedLoftInterpolation::ConvexCorresponding { lower, upper } => {
                classify_convex_loft_section(lower, upper, &local_parameter, &profile_point)?
            }
        };
        match profile_location {
            ContourPointLocation::Outside => Ok(SolidPointLocation::Outside),
            ContourPointLocation::Boundary => Ok(SolidPointLocation::Boundary),
            ContourPointLocation::Inside
                if t_order_min == std::cmp::Ordering::Equal
                    || t_order_max == std::cmp::Ordering::Equal =>
            {
                Ok(SolidPointLocation::Boundary)
            }
            ContourPointLocation::Inside => Ok(SolidPointLocation::Inside),
        }
    }

    /// Locate the section by affine progress or a certified monotone path
    /// intersection. Preserve selected points for profile and hole tests.
    /// The two end sections and swept contour boundaries bound material.
    /// A monotone sweep with an unresolved planar predicate gets one retry
    /// reducing the trajectory, frame and polygon coordinates where possible.
    /// Reduction costs depend on the control expressions and coefficient sizes.
    /// Unavailable projections and remaining unresolved comparisons propagate.
    pub(in crate::topology) fn classify_point_against_curve_sweep(
        &self,
        sweep: &CertifiedCurveSweepShell,
        point: &Point3,
    ) -> Result<SolidPointLocation, QueryError> {
        let result = Self::classify_sweep_section(sweep, point);
        if sweep.progress != SweepProgress::Monotone {
            return result;
        }
        let Err(QueryError::Geometry(GeometryError::PlanarClassificationUnresolved(
            hypercurve::UncertaintyReason::Predicate,
        ))) = &result
        else {
            return result;
        };

        let reduced = sweep.reduced_for_classification()?;
        Self::classify_sweep_section(&reduced, point)
    }

    /// Classify in the supplied frame with the original section and progress proofs.
    fn classify_sweep_section(
        sweep: &CertifiedCurveSweepShell,
        point: &Point3,
    ) -> Result<SolidPointLocation, QueryError> {
        let start = sweep
            .path
            .evaluate_real(sweep.path.domain().represented_start()?)?;
        let end = sweep
            .path
            .evaluate_real(sweep.path.domain().represented_end()?)?;
        let start_u = Vector3::from(
            sweep
                .u_path
                .evaluate_real(sweep.u_path.domain().represented_start()?)?,
        );
        let start_v = Vector3::from(
            sweep
                .v_path
                .evaluate_real(sweep.v_path.domain().represented_start()?)?,
        );
        let (lower_order, upper_order, profile_point) = match sweep.progress {
            SweepProgress::Affine => {
                let normal = start_u.cross(&start_v);
                let progress = normal.dot(&(end - &start));
                let parameter = (normal.dot(&(point - &start)) / &progress)
                    .map_err(|problem| QueryError::from(GeometryError::Numeric(problem)))?;
                let lower_order = decided_model_order(compare_reals(
                    &parameter,
                    &Real::zero(),
                    crate::STRICT_PREDICATES,
                ))?;
                let upper_order = decided_model_order(compare_reals(
                    &parameter,
                    &Real::one(),
                    crate::STRICT_PREDICATES,
                ))?;
                if lower_order == std::cmp::Ordering::Less
                    || upper_order == std::cmp::Ordering::Greater
                {
                    return Ok(SolidPointLocation::Outside);
                }
                let path_point = sweep.path.evaluate_real(&parameter)?;
                let u = Vector3::from(sweep.u_path.evaluate_real(&parameter)?);
                let v = Vector3::from(sweep.v_path.evaluate_real(&parameter)?);
                let profile_point = project_point_to_plane_frame(point, &path_point, &u, &v)
                    .map_err(build_error_geometry)?;
                (lower_order, upper_order, profile_point.into())
            }
            SweepProgress::Monotone => {
                let Some(section) =
                    monotone_sweep_section(sweep, point, &start, &end, &start_u, &start_v)?
                else {
                    return Ok(SolidPointLocation::Outside);
                };
                section
            }
        };
        let classify = |contour: &Contour2| -> Result<_, QueryError> {
            let classified = match profile_point.coordinates() {
                Some(coordinates) => crate::error::classified(contour.classify_point(coordinates)),
                // A selected section point keeps its root; Hypercurve's
                // retained-point classifier decides it on the same boundary.
                None => {
                    crate::error::classified(
                        CurvePath2::try_new(crate::reservation::collect_geometry(
                            contour.segments().iter().cloned().map(|segment| {
                                Curve2::try_from(segment).map_err(GeometryError::from)
                            }),
                        )?)
                        .map_err(GeometryError::from)?
                        .classify_point(&profile_point),
                    )
                }
            };
            Ok(classified.map_err(GeometryError::from)?)
        };
        let location = match classify(&sweep.profile)? {
            Classification::Decided(location) => location,
            Classification::Uncertain(reason) => {
                return Err(GeometryError::PlanarClassificationUnresolved(reason).into());
            }
        };
        match location {
            ContourPointLocation::Outside => return Ok(SolidPointLocation::Outside),
            ContourPointLocation::Boundary => return Ok(SolidPointLocation::Boundary),
            ContourPointLocation::Inside => {}
        }
        for hole in &sweep.holes {
            match classify(hole)? {
                Classification::Decided(ContourPointLocation::Inside) => {
                    return Ok(SolidPointLocation::Outside);
                }
                Classification::Decided(ContourPointLocation::Boundary) => {
                    return Ok(SolidPointLocation::Boundary);
                }
                Classification::Decided(ContourPointLocation::Outside) => {}
                Classification::Uncertain(reason) => {
                    return Err(GeometryError::PlanarClassificationUnresolved(reason).into());
                }
            }
        }
        if lower_order == std::cmp::Ordering::Equal || upper_order == std::cmp::Ordering::Equal {
            Ok(SolidPointLocation::Boundary)
        } else {
            Ok(SolidPointLocation::Inside)
        }
    }

    /// Apply retained axial, radial or cylinder restrictions and test the
    /// sphere and any strict cavities. Cavity boundaries belong to the solid,
    /// while cavity interiors are outside.
    pub(in crate::topology) fn classify_point_against_sphere(
        &self,
        sphere: &CertifiedSphereShell,
        point: &Point3,
    ) -> Result<SolidPointLocation, QueryError> {
        if let CertifiedSphereRegion::FiniteCylinder(region) = &sphere.region {
            return self.classify_point_against_sphere_finite_cylinder(sphere, region, point);
        }
        let radial_boundary = if let CertifiedSphereRegion::Radial(clip) = &sphere.region {
            let offset = point - &sphere.center;
            let axial = offset.dot(&clip.axis);
            let radial = offset - clip.axis.clone() * axial;
            let radial_order = decided_model_order(compare_reals(
                &radial.norm_squared(),
                &(&clip.radius * &clip.radius),
                crate::STRICT_PREDICATES,
            ))?;
            if matches!(
                (clip.side, radial_order),
                (
                    CertifiedSphereRadialSide::Inside,
                    std::cmp::Ordering::Greater
                ) | (CertifiedSphereRadialSide::Outside, std::cmp::Ordering::Less)
            ) {
                return Ok(SolidPointLocation::Outside);
            }
            match radial_order {
                std::cmp::Ordering::Equal => true,
                std::cmp::Ordering::Less | std::cmp::Ordering::Greater => false,
            }
        } else {
            false
        };
        let clip_orders = if let CertifiedSphereRegion::Axial(clip) = &sphere.region {
            let height = (point - &sphere.center).dot(&clip.axis);
            let min =
                decided_model_order(compare_reals(&height, &clip.min, crate::STRICT_PREDICATES))?;
            let max =
                decided_model_order(compare_reals(&height, &clip.max, crate::STRICT_PREDICATES))?;
            if min == std::cmp::Ordering::Less || max == std::cmp::Ordering::Greater {
                return Ok(SolidPointLocation::Outside);
            }
            Some((min, max))
        } else {
            None
        };
        let distance_squared = (point - &sphere.center).norm_squared();
        let radius_squared = &sphere.radius * &sphere.radius;
        match decided_model_order(compare_reals(
            &distance_squared,
            &radius_squared,
            crate::STRICT_PREDICATES,
        ))? {
            std::cmp::Ordering::Greater => return Ok(SolidPointLocation::Outside),
            std::cmp::Ordering::Equal => return Ok(SolidPointLocation::Boundary),
            std::cmp::Ordering::Less => {}
        }
        if radial_boundary
            || clip_orders.is_some_and(|(min, max)| {
                min == std::cmp::Ordering::Equal || max == std::cmp::Ordering::Equal
            })
        {
            return Ok(SolidPointLocation::Boundary);
        }
        for void in &sphere.voids {
            let location = match void {
                CertifiedSphereVoid::Sphere { center, radius } => {
                    match decided_model_order(compare_reals(
                        &(point - center).norm_squared(),
                        &(radius * radius),
                        crate::STRICT_PREDICATES,
                    ))? {
                        std::cmp::Ordering::Less => SolidPointLocation::Inside,
                        std::cmp::Ordering::Equal => SolidPointLocation::Boundary,
                        std::cmp::Ordering::Greater => SolidPointLocation::Outside,
                    }
                }
                CertifiedSphereVoid::Cylinder(slot) => {
                    let [cylinder] = slot.as_ref();
                    let offset = point - &cylinder.origin;
                    let axial = offset.dot(&cylinder.axis);
                    let min = decided_model_order(compare_reals(
                        &axial,
                        &cylinder.v_min,
                        crate::STRICT_PREDICATES,
                    ))?;
                    let max = decided_model_order(compare_reals(
                        &axial,
                        &cylinder.v_max,
                        crate::STRICT_PREDICATES,
                    ))?;
                    if min == std::cmp::Ordering::Less || max == std::cmp::Ordering::Greater {
                        SolidPointLocation::Outside
                    } else {
                        let radial = offset - cylinder.axis.clone() * &axial;
                        match decided_model_order(compare_reals(
                            &radial.norm_squared(),
                            &(&cylinder.radius * &cylinder.radius),
                            crate::STRICT_PREDICATES,
                        ))? {
                            std::cmp::Ordering::Greater => SolidPointLocation::Outside,
                            std::cmp::Ordering::Equal => SolidPointLocation::Boundary,
                            std::cmp::Ordering::Less
                                if min == std::cmp::Ordering::Equal
                                    || max == std::cmp::Ordering::Equal =>
                            {
                                SolidPointLocation::Boundary
                            }
                            std::cmp::Ordering::Less => SolidPointLocation::Inside,
                        }
                    }
                }
            };
            match location {
                SolidPointLocation::Inside => return Ok(SolidPointLocation::Outside),
                SolidPointLocation::Boundary => return Ok(SolidPointLocation::Boundary),
                SolidPointLocation::Outside => {}
            }
        }
        Ok(SolidPointLocation::Inside)
    }

    /// Combine the sphere and capped cylinder locations according to the
    /// certified union, intersection or sphere-minus-cylinder operation.
    /// A buried interface is classified by the surrounding material.
    pub(in crate::topology) fn classify_point_against_sphere_finite_cylinder(
        &self,
        sphere: &CertifiedSphereShell,
        cylinder: &CertifiedSphereFiniteCylinderRegion,
        point: &Point3,
    ) -> Result<SolidPointLocation, QueryError> {
        let sphere_order = decided_model_order(compare_reals(
            &(point - &sphere.center).norm_squared(),
            &(&sphere.radius * &sphere.radius),
            crate::STRICT_PREDICATES,
        ))?;
        let offset = point - &cylinder.origin;
        let axial = offset.dot(&cylinder.axis);
        let axial_min = decided_model_order(compare_reals(
            &axial,
            &cylinder.v_min,
            crate::STRICT_PREDICATES,
        ))?;
        let axial_max = decided_model_order(compare_reals(
            &axial,
            &cylinder.v_max,
            crate::STRICT_PREDICATES,
        ))?;
        let cylinder_location =
            if axial_min == std::cmp::Ordering::Less || axial_max == std::cmp::Ordering::Greater {
                SolidPointLocation::Outside
            } else {
                let radial = offset - cylinder.axis.clone() * &axial;
                match decided_model_order(compare_reals(
                    &radial.norm_squared(),
                    &(&cylinder.radius * &cylinder.radius),
                    crate::STRICT_PREDICATES,
                ))? {
                    std::cmp::Ordering::Greater => SolidPointLocation::Outside,
                    std::cmp::Ordering::Equal => SolidPointLocation::Boundary,
                    std::cmp::Ordering::Less
                        if axial_min == std::cmp::Ordering::Equal
                            || axial_max == std::cmp::Ordering::Equal =>
                    {
                        SolidPointLocation::Boundary
                    }
                    std::cmp::Ordering::Less => SolidPointLocation::Inside,
                }
            };
        let sphere_location = match sphere_order {
            std::cmp::Ordering::Less => SolidPointLocation::Inside,
            std::cmp::Ordering::Equal => SolidPointLocation::Boundary,
            std::cmp::Ordering::Greater => SolidPointLocation::Outside,
        };
        Ok(match cylinder.operation {
            CertifiedSphereFiniteCylinderOperation::Union => {
                match (sphere_location, cylinder_location) {
                    (SolidPointLocation::Inside, _) | (_, SolidPointLocation::Inside) => {
                        SolidPointLocation::Inside
                    }
                    (SolidPointLocation::Boundary, _) | (_, SolidPointLocation::Boundary) => {
                        SolidPointLocation::Boundary
                    }
                    (SolidPointLocation::Outside, SolidPointLocation::Outside) => {
                        SolidPointLocation::Outside
                    }
                }
            }
            CertifiedSphereFiniteCylinderOperation::Intersection => {
                match (sphere_location, cylinder_location) {
                    (SolidPointLocation::Outside, _) | (_, SolidPointLocation::Outside) => {
                        SolidPointLocation::Outside
                    }
                    (SolidPointLocation::Boundary, _) | (_, SolidPointLocation::Boundary) => {
                        SolidPointLocation::Boundary
                    }
                    (SolidPointLocation::Inside, SolidPointLocation::Inside) => {
                        SolidPointLocation::Inside
                    }
                }
            }
            CertifiedSphereFiniteCylinderOperation::Difference => {
                match (sphere_location, cylinder_location) {
                    (SolidPointLocation::Outside, _) | (_, SolidPointLocation::Inside) => {
                        SolidPointLocation::Outside
                    }
                    (SolidPointLocation::Boundary, _)
                    | (SolidPointLocation::Inside, SolidPointLocation::Boundary) => {
                        SolidPointLocation::Boundary
                    }
                    (SolidPointLocation::Inside, SolidPointLocation::Outside) => {
                        SolidPointLocation::Inside
                    }
                }
            }
        })
    }

    /// Combine exact squared-distance orders for the two admitted balls.
    /// Apply the retained operation in operand order, excluding buried caps
    /// and preserving exposed interfaces.
    pub(in crate::topology) fn classify_point_against_sphere_pair(
        &self,
        pair: &CertifiedSpherePairShell,
        point: &Point3,
    ) -> Result<SolidPointLocation, QueryError> {
        let first = decided_model_order(compare_reals(
            &(point - &pair.first_center).norm_squared(),
            &(&pair.first_radius * &pair.first_radius),
            crate::STRICT_PREDICATES,
        ))?;
        let second = decided_model_order(compare_reals(
            &(point - &pair.second_center).norm_squared(),
            &(&pair.second_radius * &pair.second_radius),
            crate::STRICT_PREDICATES,
        ))?;
        Ok(match pair.kind {
            CertifiedSpherePairKind::Union => {
                if first == std::cmp::Ordering::Less || second == std::cmp::Ordering::Less {
                    SolidPointLocation::Inside
                } else if first == std::cmp::Ordering::Equal || second == std::cmp::Ordering::Equal
                {
                    SolidPointLocation::Boundary
                } else {
                    SolidPointLocation::Outside
                }
            }
            CertifiedSpherePairKind::Intersection => {
                if first == std::cmp::Ordering::Greater || second == std::cmp::Ordering::Greater {
                    SolidPointLocation::Outside
                } else if first == std::cmp::Ordering::Equal || second == std::cmp::Ordering::Equal
                {
                    SolidPointLocation::Boundary
                } else {
                    SolidPointLocation::Inside
                }
            }
            CertifiedSpherePairKind::Difference => match (first, second) {
                (std::cmp::Ordering::Greater, _) => SolidPointLocation::Outside,
                (std::cmp::Ordering::Equal, std::cmp::Ordering::Less) => {
                    SolidPointLocation::Outside
                }
                (std::cmp::Ordering::Equal, _) => SolidPointLocation::Boundary,
                (std::cmp::Ordering::Less, std::cmp::Ordering::Less) => SolidPointLocation::Outside,
                (std::cmp::Ordering::Less, std::cmp::Ordering::Equal) => {
                    SolidPointLocation::Boundary
                }
                (std::cmp::Ordering::Less, std::cmp::Ordering::Greater) => {
                    SolidPointLocation::Inside
                }
            },
        })
    }

    /// Apply any height and angular clips before testing the implicit
    /// ring-torus polynomial. A point on a clipping plane belongs to the
    /// boundary only within the tube or on its surface.
    pub(in crate::topology) fn classify_point_against_torus(
        &self,
        torus: &CertifiedTorusShell,
        point: &Point3,
    ) -> Result<SolidPointLocation, QueryError> {
        let offset = point - &torus.center;
        let axial = offset.dot(&torus.axis);
        let region_boundary = match &torus.region {
            CertifiedTorusRegion::Whole => false,
            CertifiedTorusRegion::Axial { min, max }
            | CertifiedTorusRegion::SectorBand { min, max, .. } => {
                let min_order =
                    decided_model_order(compare_reals(&axial, min, crate::STRICT_PREDICATES))?;
                let max_order =
                    decided_model_order(compare_reals(&axial, max, crate::STRICT_PREDICATES))?;
                if min_order == std::cmp::Ordering::Less || max_order == std::cmp::Ordering::Greater
                {
                    return Ok(SolidPointLocation::Outside);
                }
                let angular_boundary =
                    if let CertifiedTorusRegion::SectorBand { angular, .. } = &torus.region {
                        match angular.classify_offset(&offset)? {
                            SolidPointLocation::Outside => return Ok(SolidPointLocation::Outside),
                            SolidPointLocation::Inside => false,
                            SolidPointLocation::Boundary => true,
                        }
                    } else {
                        false
                    };
                angular_boundary
                    || min_order == std::cmp::Ordering::Equal
                    || max_order == std::cmp::Ordering::Equal
            }
            CertifiedTorusRegion::LongitudinalHalf { interior_normal } => {
                match decided_model_order(compare_reals(
                    &offset.dot(interior_normal),
                    &Real::zero(),
                    crate::STRICT_PREDICATES,
                ))? {
                    std::cmp::Ordering::Less => return Ok(SolidPointLocation::Outside),
                    std::cmp::Ordering::Equal => true,
                    std::cmp::Ordering::Greater => false,
                }
            }
        };
        let radial = offset - torus.axis.clone() * &axial;
        let radial_squared = radial.norm_squared();
        let major_squared = &torus.major_radius * &torus.major_radius;
        let minor_squared = &torus.minor_radius * &torus.minor_radius;
        let implicit_base = &radial_squared + &axial * &axial + &major_squared - &minor_squared;
        let left = &implicit_base * &implicit_base;
        let right = Real::from(4) * major_squared * radial_squared;
        Ok(
            match decided_model_order(compare_reals(&left, &right, crate::STRICT_PREDICATES))? {
                std::cmp::Ordering::Less if region_boundary => SolidPointLocation::Boundary,
                std::cmp::Ordering::Less => SolidPointLocation::Inside,
                std::cmp::Ordering::Equal => SolidPointLocation::Boundary,
                std::cmp::Ordering::Greater => SolidPointLocation::Outside,
            },
        )
    }

    /// Recover section coordinates and height in the transported frame.
    /// Select the containing open band. On an event plane compare both
    /// one-sided locations, treating absent bands as exterior and any
    /// change in location as boundary.
    fn classify_point_against_axial(
        axial: &CertifiedAxialShell,
        point: &Point3,
    ) -> Result<SolidPointLocation, QueryError> {
        let offset = point - &axial.origin;
        let determinant = axial.u.dot(&axial.v.cross(&axial.axis));
        let x = (offset.dot(&axial.v.cross(&axial.axis)) / &determinant)
            .map_err(GeometryError::Numeric)?;
        let y = (axial.u.dot(&offset.cross(&axial.axis)) / &determinant)
            .map_err(GeometryError::Numeric)?;
        let height =
            (axial.u.dot(&axial.v.cross(&offset)) / determinant).map_err(GeometryError::Numeric)?;
        let point = hypercurve::CurvePoint2::from(CurvePoint2::new(x, y));
        let classify = |index: Option<usize>| -> Result<SolidPointLocation, QueryError> {
            let Some(band) = index.and_then(|i| axial.bands.get(i)) else {
                return Ok(SolidPointLocation::Outside);
            };
            Ok(
                match band
                    .region
                    .classify_point(&point)
                    .map_err(GeometryError::from)?
                {
                    RegionPointLocation::Inside => SolidPointLocation::Inside,
                    RegionPointLocation::Outside => SolidPointLocation::Outside,
                    RegionPointLocation::Boundary => SolidPointLocation::Boundary,
                },
            )
        };
        for (index, event) in axial.heights.iter().enumerate() {
            match decided_model_order(compare_reals(&height, event, crate::STRICT_PREDICATES))? {
                std::cmp::Ordering::Less => return classify(index.checked_sub(1)),
                std::cmp::Ordering::Equal => {
                    let a = classify(index.checked_sub(1))?;
                    let b = classify(Some(index))?;
                    return Ok(if a == b {
                        a
                    } else {
                        SolidPointLocation::Boundary
                    });
                }
                std::cmp::Ordering::Greater => {}
            }
        }
        Ok(SolidPointLocation::Outside)
    }

    /// Invert the extrusion frame and check its cap interval. Classify
    /// the planar coordinates using the complete filled region or its
    /// admitted paths with holes. Interior footprint points on either cap
    /// are boundary points. Propagate unresolved path decisions.
    pub(in crate::topology) fn classify_point_against_prism(
        &self,
        prism: &CertifiedPrismShell,
        point: &Point3,
    ) -> Result<SolidPointLocation, QueryError> {
        let displacement = point - &prism.origin;
        let determinant = prism.u.dot(&prism.v.cross(&prism.extrusion));
        let planar_u = (displacement.dot(&prism.v.cross(&prism.extrusion)) / &determinant)
            .map_err(GeometryError::Numeric)?;
        let planar_v = (prism.u.dot(&displacement.cross(&prism.extrusion)) / &determinant)
            .map_err(GeometryError::Numeric)?;
        let extrusion_parameter = (prism.u.dot(&prism.v.cross(&displacement)) / determinant)
            .map_err(GeometryError::Numeric)?;
        let min_order = decided_model_order(compare_reals(
            &extrusion_parameter,
            &prism.parameter_min,
            crate::STRICT_PREDICATES,
        ))?;
        let max_order = decided_model_order(compare_reals(
            &extrusion_parameter,
            &prism.parameter_max,
            crate::STRICT_PREDICATES,
        ))?;
        if min_order == std::cmp::Ordering::Less || max_order == std::cmp::Ordering::Greater {
            return Ok(SolidPointLocation::Outside);
        }
        let planar = hypercurve::CurvePoint2::from(CurvePoint2::new(planar_u, planar_v));
        let planar_location = match &prism.profile {
            CertifiedPrismProfile::Paths { outer, holes, .. } => {
                match crate::error::classified(outer.classify_point(&planar))
                    .map_err(GeometryError::from)?
                {
                    Classification::Decided(ContourPointLocation::Outside) => {
                        RegionPointLocation::Outside
                    }
                    Classification::Decided(ContourPointLocation::Boundary) => {
                        RegionPointLocation::Boundary
                    }
                    Classification::Decided(ContourPointLocation::Inside) => {
                        let mut location = RegionPointLocation::Inside;
                        for hole in holes {
                            match crate::error::classified(hole.classify_point(&planar))
                                .map_err(GeometryError::from)?
                            {
                                Classification::Decided(ContourPointLocation::Inside) => {
                                    location = RegionPointLocation::Outside;
                                    break;
                                }
                                Classification::Decided(ContourPointLocation::Boundary) => {
                                    location = RegionPointLocation::Boundary;
                                    break;
                                }
                                Classification::Decided(ContourPointLocation::Outside) => {}
                                Classification::Uncertain(reason) => {
                                    return Err(GeometryError::PlanarClassificationUnresolved(
                                        reason,
                                    )
                                    .into());
                                }
                            }
                        }
                        location
                    }
                    Classification::Uncertain(reason) => {
                        return Err(GeometryError::PlanarClassificationUnresolved(reason).into());
                    }
                }
            }
            CertifiedPrismProfile::CurveRegion { region, .. } => {
                match crate::error::classified(region.classify_point(&planar))
                    .map_err(GeometryError::from)?
                {
                    Classification::Decided(location) => location,
                    Classification::Uncertain(reason) => {
                        return Err(GeometryError::PlanarClassificationUnresolved(reason).into());
                    }
                }
            }
        };
        match planar_location {
            RegionPointLocation::Outside => return Ok(SolidPointLocation::Outside),
            RegionPointLocation::Boundary => return Ok(SolidPointLocation::Boundary),
            RegionPointLocation::Inside => {}
        }
        if min_order == std::cmp::Ordering::Equal || max_order == std::cmp::Ordering::Equal {
            Ok(SolidPointLocation::Boundary)
        } else {
            Ok(SolidPointLocation::Inside)
        }
    }

    /// Map a pcurve parameter to the canonical spatial parameter using
    /// the validated affine, coordinate or directed angular relation.
    /// Reject unknown use IDs and propagate parameter evaluation failures.
    pub fn edge_parameter_at(
        &self,
        edge_use: EdgeUseId,
        pcurve_parameter: &Parameter,
    ) -> Result<Parameter, QueryError> {
        crate::context::strict(|| {
            let edge_use_record = self
                .edge_use(edge_use)
                .ok_or(QueryError::InvalidReference {
                    kind: EntityKind::EdgeUse,
                    index: edge_use.index(),
                })?;
            let edge = self
                .edge(edge_use_record.edge)
                .expect("validated edge-use edge ID");
            let pcurve = self
                .pcurve(edge_use_record.pcurve)
                .expect("validated edge-use pcurve ID");
            edge_use_record
                .parameter_correspondence
                .edge_parameter(
                    pcurve,
                    &edge.domain,
                    edge_use_record.direction,
                    pcurve_parameter,
                )
                .map_err(QueryError::from)
        })
    }

    /// Invert the directed use's correspondence at a spatial parameter.
    /// Native circular charts use the exact rational conic inverse. Reject
    /// unknown uses and propagate unsupported or undecided inversions.
    pub fn pcurve_parameter_at(
        &self,
        edge_use: EdgeUseId,
        edge_parameter: &Parameter,
    ) -> Result<Parameter, QueryError> {
        crate::context::strict(|| {
            let edge_use_record = self
                .edge_use(edge_use)
                .ok_or(QueryError::InvalidReference {
                    kind: EntityKind::EdgeUse,
                    index: edge_use.index(),
                })?;
            let edge = self
                .edge(edge_use_record.edge)
                .expect("validated edge-use edge ID");
            let pcurve = self
                .pcurve(edge_use_record.pcurve)
                .expect("validated edge-use pcurve ID");
            edge_use_record
                .parameter_correspondence
                .pcurve_parameter(
                    pcurve,
                    &edge.domain,
                    edge_use_record.direction,
                    edge_parameter,
                )
                .map_err(QueryError::from)
        })
    }

    /// Count positive crossings of trimmed planes after boundary exclusion.
    /// Return `None` for a trim hit, including a boundary ambiguity. Other
    /// predicate failures propagate, as do unsupported curved supports.
    pub(in crate::topology) fn classify_point_with_ray(
        &self,
        shell: ShellId,
        point: &Point3,
        direction: &Vector3,
    ) -> Result<Option<SolidPointLocation>, QueryError> {
        let mut crossings = 0_usize;
        for face_id in &self.shell(shell).expect("validated shell ID").faces {
            let plane = self.face_plane(*face_id)?;
            let (u, v) = plane.plane_directions().expect("verified plane");
            let denominator = u.cross(v).dot(direction);
            if decided_model_order(compare_reals(
                &denominator,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == std::cmp::Ordering::Equal
            {
                continue;
            }
            let plane_value = planar_surface_value(&plane, point);
            let parameter = ((-plane_value) / denominator).map_err(GeometryError::Numeric)?;
            match decided_model_order(compare_reals(
                &parameter,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? {
                std::cmp::Ordering::Less | std::cmp::Ordering::Equal => continue,
                std::cmp::Ordering::Greater => {}
            }
            let intersection = point.clone() + direction.clone() * parameter;
            match self.classify_point_on_face(*face_id, &intersection)? {
                Classification::Decided(ContourPointLocation::Inside) => crossings += 1,
                Classification::Decided(ContourPointLocation::Outside) => {}
                Classification::Decided(ContourPointLocation::Boundary)
                | Classification::Uncertain(hypercurve::UncertaintyReason::Boundary) => {
                    return Ok(None);
                }
                Classification::Uncertain(reason) => {
                    return Err(GeometryError::PlanarClassificationUnresolved(reason).into());
                }
            }
        }
        Ok(Some(if crossings.is_multiple_of(2) {
            SolidPointLocation::Outside
        } else {
            SolidPointLocation::Inside
        }))
    }

    /// Classify an off-boundary point by crossing parity in one validated
    /// planar shell. Try additional directions after edge hits. Exhausting
    /// them reports boundary uncertainty without guessing a material side.
    pub(in crate::topology) fn classify_point_against_shell(
        &self,
        shell: ShellId,
        point: &Point3,
    ) -> Result<SolidPointLocation, QueryError> {
        let shell_record = self.shell(shell).expect("validated shell ID");
        for direction in shell_record.planar_ray_directions(&self.data.faces, &self.data.wires) {
            if let Some(location) = self.classify_point_with_ray(shell, point, &direction)? {
                return Ok(location);
            }
        }
        Err(
            GeometryError::PlanarClassificationUnresolved(hypercurve::UncertaintyReason::Boundary)
                .into(),
        )
    }

    /// Convert axial distance to a generator parameter and compare the
    /// radial distance with the cone radius at that level. Apply the
    /// longitudinal or sector cuts, retaining cap and cut boundaries.
    pub(in crate::topology) fn classify_point_against_cone_frustum(
        &self,
        frustum: &CertifiedConeFrustumShell,
        point: &Point3,
    ) -> Result<SolidPointLocation, QueryError> {
        let offset = point - &frustum.apex;
        let axial = offset.dot(&frustum.axis);
        let cosine = frustum.semi_angle.clone().cos();
        let v = (&axial / cosine).map_err(GeometryError::Numeric)?;
        let min_order =
            decided_model_order(compare_reals(&v, &frustum.v_min, crate::STRICT_PREDICATES))?;
        let max_order =
            decided_model_order(compare_reals(&v, &frustum.v_max, crate::STRICT_PREDICATES))?;
        if min_order == std::cmp::Ordering::Less || max_order == std::cmp::Ordering::Greater {
            return Ok(SolidPointLocation::Outside);
        }
        let radial = offset.clone() - frustum.axis.clone() * axial;
        let radius = v * frustum.semi_angle.clone().sin();
        let radial_order = decided_model_order(compare_reals(
            &radial.norm_squared(),
            &(&radius * &radius),
            crate::STRICT_PREDICATES,
        ))?;
        if radial_order == std::cmp::Ordering::Greater {
            return Ok(SolidPointLocation::Outside);
        }
        let region_boundary = match &frustum.region {
            CertifiedConeFrustumRegion::Whole => false,
            CertifiedConeFrustumRegion::Sector(angular) => {
                match angular.classify_offset(&offset)? {
                    SolidPointLocation::Outside => return Ok(SolidPointLocation::Outside),
                    SolidPointLocation::Inside => false,
                    SolidPointLocation::Boundary => true,
                }
            }
            CertifiedConeFrustumRegion::LongitudinalHalf { interior_normal } => {
                match decided_model_order(compare_reals(
                    &offset.dot(interior_normal),
                    &Real::zero(),
                    crate::STRICT_PREDICATES,
                ))? {
                    std::cmp::Ordering::Less => return Ok(SolidPointLocation::Outside),
                    std::cmp::Ordering::Equal => true,
                    std::cmp::Ordering::Greater => false,
                }
            }
        };
        if radial_order == std::cmp::Ordering::Equal
            || min_order == std::cmp::Ordering::Equal
            || max_order == std::cmp::Ordering::Equal
            || region_boundary
        {
            Ok(SolidPointLocation::Boundary)
        } else {
            Ok(SolidPointLocation::Inside)
        }
    }

    /// Recover a plane with the exact parameterization used by the trims.
    /// Borrow native planes. Tensor faces require a proof of an affine
    /// chart, since a plane containing the image can use different axes.
    /// Unsupported supports and undecided grid checks remain explicit.
    fn face_plane(&self, face: FaceId) -> Result<std::borrow::Cow<'_, Surface>, GeometryError> {
        let face = self.face(face).expect("validated face ID");
        let surface = self.surface(face.surface).expect("validated surface ID");
        if surface.kind() == SurfaceKind::Plane {
            return Ok(std::borrow::Cow::Borrowed(surface));
        }
        surface
            .affine_parameter_plane()?
            .map(std::borrow::Cow::Owned)
            .ok_or(GeometryError::UnsupportedIntersection)
    }

    /// Evaluate the unnormalized plane equation in the support frame.
    /// The sign follows the parameter axes before face reversal.
    pub(in crate::topology) fn face_plane_value(
        &self,
        face: FaceId,
        point: &Point3,
    ) -> Result<Real, GeometryError> {
        let plane = self.face_plane(face)?;
        Ok(planar_surface_value(&plane, point))
    }

    /// Solve the plane frame's Gram system for a coplanar point, then
    /// test the resulting chart coordinates against all retained trims.
    /// Numeric failures and unresolved containment stay explicit.
    pub(in crate::topology) fn classify_point_on_face(
        &self,
        face: FaceId,
        point: &Point3,
    ) -> Result<Classification<ContourPointLocation>, GeometryError> {
        let plane = self.face_plane(face)?;
        let point = project_point_to_surface_plane(point, &plane).map_err(build_error_geometry)?;
        self.classify_surface_parameter_on_face(face, &point.into())
    }

    /// Rebuild the exterior path followed by its holes in the face chart.
    /// Whole surfaces have no paths. Discard partial output on a refused
    /// reservation, invalid join or failed projection.
    pub(crate) fn face_curve_paths(&self, face: FaceId) -> Result<Vec<CurvePath2>, GeometryError> {
        let face = self.face(face).expect("validated face ID");
        crate::reservation::collect_geometry(
            face.boundary_wires()
                .map(|wire| self.build_model_wire_curve_path(*wire)),
        )
    }

    /// Check that all stored pcurves are line segments at one constant chart
    /// latitude. Admission of the spherical wire already checked full-turn
    /// traversal in that case. Propagate strict equality failures.
    pub(in crate::topology) fn is_spherical_latitude_wire(
        &self,
        wire: WireId,
    ) -> Result<bool, BuildError> {
        let wire = self.wire(wire).expect("validated spherical wire");
        let mut latitude = None;
        for edge_use_id in &wire.edge_uses {
            let edge_use = self
                .edge_use(*edge_use_id)
                .expect("validated spherical edge use");
            let Some(line) = self
                .pcurve(edge_use.pcurve)
                .expect("validated spherical pcurve")
                .line_segment()
            else {
                return Ok(false);
            };
            if !real_values_equal(line.start().y(), line.end().y())? {
                return Ok(false);
            }
            if let Some(expected) = &latitude {
                if !real_values_equal(line.start().y(), expected)? {
                    return Ok(false);
                }
            } else {
                latitude = Some(line.start().y().clone());
            }
        }
        Ok(latitude.is_some())
    }

    /// Recover the closed latitude interval of a trimmed spherical cap or
    /// band. Admission proves a full turn for each constant-latitude wire.
    /// A single wire may instead be a closed chart polygon, which has no
    /// such interval. Propagate failures deciding constancy or direction.
    pub(crate) fn spherical_latitude_range(
        &self,
        face: FaceId,
    ) -> Result<Option<(Real, Real)>, GeometryError> {
        let face = self.face(face).expect("validated spherical face");
        let Some(outer) = face.outer() else {
            return Ok(None);
        };
        let first_line = |wire| {
            let wire = self.wire(wire).expect("validated spherical wire");
            let edge_use = self
                .edge_use(wire.edge_uses[0])
                .expect("validated spherical use");
            self.pcurve(edge_use.pcurve)
                .expect("validated spherical pcurve")
                .line_segment()
                .ok_or(GeometryError::UnsupportedPcurveContour)
        };
        if let [upper] = face.inner() {
            return Ok(Some((
                first_line(outer)?.start().y().clone(),
                first_line(*upper)?.start().y().clone(),
            )));
        }
        if !self
            .is_spherical_latitude_wire(outer)
            .map_err(build_error_geometry)?
        {
            return Ok(None);
        }
        let line = first_line(outer)?;
        let increasing = decided_model_order(compare_reals(
            line.start().x(),
            line.end().x(),
            crate::STRICT_PREDICATES,
        ))? == std::cmp::Ordering::Less;
        let latitude = line.start().y().clone();
        let pole = (Real::pi() / Real::from(2))?;
        Ok(Some(
            if increasing == (face.orientation == Orientation::Forward) {
                (latitude, pole)
            } else {
                (-pole, latitude)
            },
        ))
    }

    /// Cache the first successful contour list for this immutable face.
    /// A whole surface caches an empty list. Failure never fills the slot.
    /// A concurrent success can supply the result, otherwise a later
    /// query can retry the complete reconstruction.
    pub(crate) fn face_contours(&self, face: FaceId) -> Result<&[Contour2], GeometryError> {
        crate::cache::get_or_try_init(&self.data.face_contours[face.index()], || {
            self.build_face_contours(face)
        })
        .map(Vec::as_slice)
    }

    /// Collect the face's contour-compatible wires in boundary order,
    /// stopping on the first unsupported or invalid loop or storage refusal.
    pub(in crate::topology) fn build_face_contours(
        &self,
        face: FaceId,
    ) -> Result<Vec<Contour2>, GeometryError> {
        let face = self.face(face).expect("validated face ID");
        crate::reservation::collect_geometry(
            face.boundary_wires()
                .map(|wire| self.build_model_wire_contour(*wire)),
        )
    }

    /// Build a line and circle contour from the stored pcurves. Retry an
    /// unsupported segment after reassembling compatible restrictions.
    /// A refused segment array stops either attempt.
    pub(in crate::topology) fn build_model_wire_contour(
        &self,
        wire: WireId,
    ) -> Result<Contour2, GeometryError> {
        let native = crate::reservation::collect_geometry(
            self.wire(wire)
                .expect("validated wire ID")
                .edge_uses
                .iter()
                .map(|edge_use| {
                    let edge_use = self.edge_use(*edge_use).expect("validated edge-use ID");
                    self.pcurve(edge_use.pcurve)
                        .expect("validated pcurve ID")
                        .segment()
                }),
        );
        match native {
            Ok(segments) => return Contour2::try_new(segments).map_err(GeometryError::from),
            Err(GeometryError::UnsupportedPcurveContour) => {}
            Err(error) => return Err(error),
        }
        wire_geometry::reassembled_contour(self.model_wire_curves(wire)?)
    }

    /// Construct a closed boundary path from the ordered query images
    /// of a validated wire. Propagate invalid chart joins.
    pub(crate) fn build_model_wire_curve_path(
        &self,
        wire: WireId,
    ) -> Result<CurvePath2, GeometryError> {
        CurvePath2::try_new(self.model_wire_curves(wire)?).map_err(GeometryError::from)
    }

    /// Reassemble compatible source restrictions for geometric queries.
    /// Topology and the original per-use parameter maps stay on the model.
    fn model_wire_curves(&self, wire: WireId) -> Result<Vec<Curve2>, GeometryError> {
        crate::topology::wire_geometry::coalesce_restrictions(self.model_wire_curve_images(wire)?)
    }

    /// One exact query image per directed use, preserving every boundary
    /// vertex. For a validated spatial line on a plane with represented
    /// endpoints, the directed projected segment can replace a nonlinear
    /// chart for image queries. Keep the original parameterization on the
    /// model. Projection and image buffer failures discard the whole list.
    pub(crate) fn model_wire_curve_images(
        &self,
        wire: WireId,
    ) -> Result<Vec<Curve2>, GeometryError> {
        let surface = self
            .face_of_wire(wire)
            .and_then(|face| self.face(face))
            .and_then(|face| self.surface(face.surface));
        let wire = self.wire(wire).expect("validated wire ID");
        self.subdivision().wire_images(wire, surface)
    }

    /// Assume a point in the support chart. Whole surfaces have no trim
    /// exclusion. For trimmed faces test the exterior and remove open hole
    /// interiors, retaining boundary and geometric uncertainty classifications.
    /// Work and storage refusals propagate as planar operation errors.
    pub(crate) fn classify_surface_parameter_on_face(
        &self,
        face: FaceId,
        point: &hypercurve::CurvePoint2,
    ) -> Result<Classification<ContourPointLocation>, GeometryError> {
        let face = self.face(face).expect("validated face ID");
        let FaceBoundary::Trimmed { outer, inner } = &face.boundary else {
            return Ok(Classification::Decided(ContourPointLocation::Inside));
        };
        let location = self
            .build_model_wire_curve_path(*outer)?
            .classify_point(point);
        #[cfg(test)]
        let location = crate::error::refusals::Query::Witness.inject(location);
        match crate::error::classified(location).map_err(GeometryError::from)? {
            Classification::Decided(ContourPointLocation::Outside) => {
                return Ok(Classification::Decided(ContourPointLocation::Outside));
            }
            Classification::Decided(ContourPointLocation::Boundary) => {
                return Ok(Classification::Decided(ContourPointLocation::Boundary));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Decided(ContourPointLocation::Inside) => {}
        }
        for wire in inner {
            match crate::error::classified(
                self.build_model_wire_curve_path(*wire)?
                    .classify_point(point),
            )
            .map_err(GeometryError::from)?
            {
                Classification::Decided(ContourPointLocation::Inside) => {
                    return Ok(Classification::Decided(ContourPointLocation::Outside));
                }
                Classification::Decided(ContourPointLocation::Boundary) => {
                    return Ok(Classification::Decided(ContourPointLocation::Boundary));
                }
                Classification::Decided(ContourPointLocation::Outside) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        Ok(Classification::Decided(ContourPointLocation::Inside))
    }

    /// Get the origin and normalized extrusion direction of a right prism,
    /// including profile holes, or the frame of an intact cylinder. Separate
    /// void shells, skew extrusions and missing proofs yield `None`.
    /// Undecided orthogonality or failed normalization propagates.
    pub(crate) fn certified_right_prism_frame(
        &self,
        solid_id: SolidId,
    ) -> Result<Option<(Point3, Vector3)>, GeometryError> {
        let Some(solid) = self.solid(solid_id) else {
            return Ok(None);
        };
        if !solid.voids.is_empty() {
            return Ok(None);
        }
        if let Some(prism) = self
            .data
            .certified_prisms
            .get(solid_id.index())
            .and_then(Option::as_ref)
        {
            for direction in [&prism.u, &prism.v] {
                if decided_model_order(compare_reals(
                    &direction.dot(&prism.extrusion),
                    &Real::zero(),
                    crate::STRICT_PREDICATES,
                ))? != std::cmp::Ordering::Equal
                {
                    return Ok(None);
                }
            }
            return Ok(Some((
                prism.origin.clone(),
                prism
                    .extrusion
                    .clone()
                    .normalize_checked()
                    .map_err(GeometryError::Numeric)?,
            )));
        }
        Ok(self
            .certified_cylinder_profile(solid_id)
            .map(|cylinder| (cylinder.origin, cylinder.axis)))
    }

    /// Recover a vertical product for Boolean dispatch. Exclude separate
    /// cavities. A horizontal certified profile with vertical extrusion
    /// can supply the footprint even for selected vertices. Otherwise
    /// check both height levels and the xy alignment of connecting edges,
    /// then union the projected top faces, retaining holes and partitions.
    /// A certified vertical cylinder can have intermediate vertices on
    /// its wall. Its complete disk product is independent of that tiling.
    /// For selected vertices use the intact cylinder proof directly. The
    /// cap heights follow the signed axis even after reflection.
    /// Return `None` for an ineligible operand and propagate proof failures.
    /// A refused vertex set, boundary buffer or loop table stops recovery.
    /// During projection only an unsupported segment prompts a retry from
    /// the complete prism certificate.
    pub(crate) fn certified_z_prism_profile(
        &self,
        solid_id: SolidId,
    ) -> Result<Option<CertifiedZPrismProfile>, GeometryError> {
        use crate::reservation::{geometry_vec, insert_geometry, reserved_geometry_buffer};

        let Some(solid) = self.solid(solid_id) else {
            return Ok(None);
        };
        if !solid.voids.is_empty() {
            return Ok(None);
        }
        let shell = self
            .shell(solid.outer)
            .expect("validated solid shell reference");
        let certified_translation_family = self
            .data
            .certified_prisms
            .get(solid_id.index())
            .is_some_and(Option::is_some)
            || self
                .data
                .certified_cylinders
                .get(solid_id.index())
                .and_then(Option::as_ref)
                .is_some_and(|cylinder| cylinder.sphere_subtraction.is_none())
            || shell.faces.iter().all(|face| {
                matches!(
                    self.surface(self.face(*face).expect("validated shell face").surface())
                        .expect("validated face surface")
                        .kind(),
                    SurfaceKind::Plane | SurfaceKind::Extrusion
                )
            });
        if !certified_translation_family {
            return Ok(None);
        }
        let prism = self
            .data
            .certified_prisms
            .get(solid_id.index())
            .and_then(Option::as_ref);
        // Cold admission derives complete cap paths, while construction may
        // retain a CurveRegion directly. Both are shell certificates; neither
        // may be replaced by an endpoint polygon when a cap is nonlinear.
        let certified_region = || -> Result<Option<CurveRegion2>, GeometryError> {
            let Some(CertifiedPrismShell {
                profile,
                origin,
                u,
                v,
                extrusion,
                ..
            }) = prism
            else {
                return Ok(None);
            };
            let zero = Real::zero();
            let horizontal_profile =
                decided_model_order(compare_reals(&u.0[2], &zero, crate::STRICT_PREDICATES))?
                    == std::cmp::Ordering::Equal
                    && decided_model_order(compare_reals(
                        &v.0[2],
                        &zero,
                        crate::STRICT_PREDICATES,
                    ))? == std::cmp::Ordering::Equal;
            let vertical_extrusion = decided_model_order(compare_reals(
                &extrusion.0[0],
                &zero,
                crate::STRICT_PREDICATES,
            ))? == std::cmp::Ordering::Equal
                && decided_model_order(compare_reals(
                    &extrusion.0[1],
                    &zero,
                    crate::STRICT_PREDICATES,
                ))? == std::cmp::Ordering::Equal;
            if horizontal_profile && vertical_extrusion {
                let region = match profile {
                    CertifiedPrismProfile::CurveRegion { region, .. } => {
                        std::borrow::Cow::Borrowed(region)
                    }
                    CertifiedPrismProfile::Paths { outer, holes, .. } => {
                        let mut paths = reserved_geometry_buffer(1 + holes.len())?;
                        paths.push(outer.clone());
                        paths.extend_from_slice(holes);
                        std::borrow::Cow::Owned(region_from_outer_and_holes(&paths)?)
                    }
                };
                let region = region
                    .transform_affine(&u.0[0], &v.0[0], &u.0[1], &v.0[1], &origin.x, &origin.y)
                    .map_err(GeometryError::from)?;
                return Ok(Some(region));
            }
            Ok(None)
        };
        let mut vertex_ids = HashSet::new();
        for face_id in &shell.faces {
            let face = self.face(*face_id).expect("validated shell face");
            for wire_id in face.boundary_wires() {
                let wire = self.wire(*wire_id).expect("validated face wire");
                for edge_use_id in &wire.edge_uses {
                    let edge_use = self
                        .edge_use(*edge_use_id)
                        .expect("validated wire edge use");
                    let edge = self.edge(edge_use.edge).expect("validated edge reference");
                    insert_geometry(&mut vertex_ids, edge.start)?;
                    insert_geometry(&mut vertex_ids, edge.end)?;
                    if edge_use.direction == Direction::Forward {
                        let endpoints = [edge.start, edge.end]
                            .map(|vertex| self.vertex(vertex).expect("validated vertex").point());
                        if endpoints
                            .iter()
                            .any(|point| point.try_coordinates().is_none())
                        {
                            if prism.is_none()
                                && let Some(cylinder) = self.certified_cylinder_profile(solid_id)
                            {
                                return cylinder.vertical_product();
                            }
                            // The complete admitted prism, its horizontal frame
                            // and vertical extrusion prove R x [z0,z1]. Selected
                            // cap subdivisions need no independent vertex scalars.
                            let (Some(prism), Some(region)) = (prism, certified_region()?) else {
                                return Ok(None);
                            };
                            let z0 = prism.origin.z.clone();
                            let z1 = &z0 + &prism.extrusion.0[2];
                            let (z_min, z_max) = match decided_model_order(compare_reals(
                                &z0,
                                &z1,
                                crate::STRICT_PREDICATES,
                            ))? {
                                std::cmp::Ordering::Less => (z0, z1),
                                std::cmp::Ordering::Greater => (z1, z0),
                                std::cmp::Ordering::Equal => return Ok(None),
                            };
                            return Ok(Some(CertifiedZPrismProfile {
                                region,
                                z_min,
                                z_max,
                            }));
                        }
                        let start = self
                            .vertex(edge.start)
                            .expect("validated vertex")
                            .represented_point()?;
                        let end = self
                            .vertex(edge.end)
                            .expect("validated vertex")
                            .represented_point()?;
                        // Two endpoint levels alone also describe a skew prism.
                        // A world-Z product requires its connecting edges to
                        // retain x/y, in addition to the admitted shell proof.
                        if !real_values_equal(&start.z, &end.z).map_err(build_error_geometry)?
                            && (!real_values_equal(&start.x, &end.x)
                                .map_err(build_error_geometry)?
                                || !real_values_equal(&start.y, &end.y)
                                    .map_err(build_error_geometry)?)
                        {
                            return Ok(None);
                        }
                    }
                }
            }
        }
        let Some(first_id) = vertex_ids.iter().next() else {
            return Ok(None);
        };
        let first = self
            .vertex(*first_id)
            .expect("validated vertex")
            .represented_point()?;
        let mut z_min = first.z.clone();
        let mut z_max = first.z.clone();
        for vertex_id in &vertex_ids {
            let z = &self
                .vertex(*vertex_id)
                .expect("validated vertex")
                .represented_point()?
                .z;
            if decided_model_order(compare_reals(z, &z_min, crate::STRICT_PREDICATES))?
                == std::cmp::Ordering::Less
            {
                z_min = z.clone();
            }
            if decided_model_order(compare_reals(z, &z_max, crate::STRICT_PREDICATES))?
                == std::cmp::Ordering::Greater
            {
                z_max = z.clone();
            }
        }
        if decided_model_order(compare_reals(&z_min, &z_max, crate::STRICT_PREDICATES))?
            != std::cmp::Ordering::Less
        {
            return Ok(None);
        }
        for vertex_id in &vertex_ids {
            let z = &self
                .vertex(*vertex_id)
                .expect("validated vertex")
                .represented_point()?
                .z;
            let at_min = decided_model_order(compare_reals(z, &z_min, crate::STRICT_PREDICATES))?
                == std::cmp::Ordering::Equal;
            let at_max = decided_model_order(compare_reals(z, &z_max, crate::STRICT_PREDICATES))?
                == std::cmp::Ordering::Equal;
            if !at_min && !at_max {
                // A horizontal seam between cylindrical wall bands, or a
                // split axial edge, adds a level without creating a cap.
                // Only the intact vertical cylinder proof licenses this
                // exception. Keep using the actual upper cap below.
                if let Some(cylinder) = self.certified_cylinder_profile(solid_id)
                    && real_values_equal(&cylinder.axis[0], &Real::zero())
                        .map_err(build_error_geometry)?
                    && real_values_equal(&cylinder.axis[1], &Real::zero())
                        .map_err(build_error_geometry)?
                {
                    break;
                }
                return Ok(None);
            }
        }

        if prism
            .is_some_and(|prism| matches!(prism.profile, CertifiedPrismProfile::CurveRegion { .. }))
            && let Some(region) = certified_region()?
        {
            return Ok(Some(CertifiedZPrismProfile {
                region,
                z_min,
                z_max,
            }));
        }

        let mut top_region = None::<CurveRegion2>;
        for face_id in &shell.faces {
            let face = self.face(*face_id).expect("validated shell face");
            let mut profiles = reserved_geometry_buffer(face.inner().len() + 1)?;
            let mut is_top = true;
            for wire_id in face.boundary_wires() {
                let wire = self.wire(*wire_id).expect("validated cap wire");
                let mut segments = reserved_geometry_buffer(wire.edge_uses.len())?;
                for edge_use_id in &wire.edge_uses {
                    let (start, end) = self.directed_vertices(*edge_use_id);
                    let point = self
                        .vertex(start)
                        .expect("validated vertex")
                        .represented_point()?;
                    let endpoint = self
                        .vertex(end)
                        .expect("validated vertex")
                        .represented_point()?;
                    // A reversed side can start at the top cap. Reject its
                    // axial edge before projection could collapse it to a point.
                    if decided_model_order(compare_reals(
                        &point.z,
                        &z_max,
                        crate::STRICT_PREDICATES,
                    ))? != std::cmp::Ordering::Equal
                        || decided_model_order(compare_reals(
                            &endpoint.z,
                            &z_max,
                            crate::STRICT_PREDICATES,
                        ))? != std::cmp::Ordering::Equal
                    {
                        is_top = false;
                        break;
                    }
                    let segment = self.projected_model_cap_segment(*edge_use_id, point, endpoint);
                    match segment {
                        Ok(segment) => segments.push(segment),
                        Err(GeometryError::UnsupportedPcurveContour) => {
                            let region = certified_region()?
                                .ok_or(GeometryError::UnsupportedPcurveContour)?;
                            return Ok(Some(CertifiedZPrismProfile {
                                region,
                                z_min,
                                z_max,
                            }));
                        }
                        Err(error) => return Err(error),
                    }
                }
                if !is_top {
                    break;
                }
                profiles.push(Contour2::try_new(segments).map_err(GeometryError::from)?);
            }
            if is_top && !profiles.is_empty() {
                let outer = profiles.remove(0);
                let region =
                    CurveRegion2::try_from_native_contours(geometry_vec([outer])?, profiles)
                        .map_err(GeometryError::from)?;
                // A shape-preserving partition can split a cap into several
                // faces. The profile is their complete material cover, not
                // whichever face happens to occur first in the arena.
                top_region = Some(match top_region {
                    None => region,
                    Some(previous) => previous
                        .boolean_region(&region, BooleanOp::Union)
                        .map_err(GeometryError::from)?,
                });
            }
        }
        Ok(top_region.map(|region| CertifiedZPrismProfile {
            region,
            z_min,
            z_max,
        }))
    }

    /// Expose the center and radius only for an intact sphere with no
    /// clipping relation or cavity. Missing or ineligible slots yield `None`.
    pub(crate) fn certified_sphere_profile(
        &self,
        solid: SolidId,
    ) -> Option<CertifiedSphereProfile> {
        self.data
            .certified_spheres
            .get(solid.index())
            .and_then(Option::as_ref)
            .filter(|sphere| {
                sphere.voids.is_empty() && matches!(sphere.region, CertifiedSphereRegion::Whole)
            })
            .map(|sphere| CertifiedSphereProfile {
                center: sphere.center.clone(),
                radius: sphere.radius.clone(),
            })
    }

    /// Expose the full finite cylinder for pairwise operations only when
    /// its proof carries no spherical subtraction.
    pub(crate) fn certified_cylinder_profile(
        &self,
        solid: SolidId,
    ) -> Option<CertifiedCylinderProfile> {
        self.data
            .certified_cylinders
            .get(solid.index())
            .and_then(Option::as_ref)
            .filter(|cylinder| cylinder.sphere_subtraction.is_none())
            .map(|cylinder| CertifiedCylinderProfile {
                origin: cylinder.origin.clone(),
                axis: cylinder.axis.clone(),
                radius: cylinder.radius.clone(),
                v_min: cylinder.v_min.clone(),
                v_max: cylinder.v_max.clone(),
            })
    }

    /// Return the generator interval and support of an uncut frustum.
    /// Reject partial angular selections and absent slots with `None`.
    pub(crate) fn certified_cone_frustum_profile(
        &self,
        solid: SolidId,
    ) -> Option<CertifiedConeFrustumProfile> {
        self.data
            .certified_cone_frustums
            .get(solid.index())
            .and_then(Option::as_ref)
            .filter(|frustum| matches!(frustum.region, CertifiedConeFrustumRegion::Whole))
            .map(|frustum| CertifiedConeFrustumProfile {
                apex: frustum.apex.clone(),
                axis: frustum.axis.clone(),
                semi_angle: frustum.semi_angle.clone(),
                v_min: frustum.v_min.clone(),
                v_max: frustum.v_max.clone(),
            })
    }

    /// Expose both radii and the axis only for an intact ring torus.
    /// Absent slots and clipped regions yield `None`.
    pub(crate) fn certified_torus_profile(&self, solid: SolidId) -> Option<CertifiedTorusProfile> {
        self.data
            .certified_tori
            .get(solid.index())
            .and_then(Option::as_ref)
            .filter(|torus| matches!(torus.region, CertifiedTorusRegion::Whole))
            .map(|torus| CertifiedTorusProfile {
                center: torus.center.clone(),
                axis: torus.axis.clone(),
                major_radius: torus.major_radius.clone(),
                minor_radius: torus.minor_radius.clone(),
            })
    }

    /// Borrow the full turn and all of its cavity meridians from this
    /// revision. A missing certificate or out-of-range ID returns `None`.
    pub(crate) fn certified_revolution_profile(
        &self,
        solid: SolidId,
    ) -> Option<&CertifiedRevolutionShell> {
        self.data.certified_revolutions.get(solid.index())?.as_ref()
    }

    /// Project a horizontal cap edge into xy in use order. For circles
    /// recover winding from the directed tangent and radius. Reject a zero
    /// cross product or a carrier outside the line and circle families.
    pub(in crate::topology) fn projected_model_cap_segment(
        &self,
        edge_use_id: EdgeUseId,
        start: &Point3,
        end: &Point3,
    ) -> Result<Segment2, GeometryError> {
        let edge_use = self
            .edge_use(edge_use_id)
            .expect("validated cap edge-use reference");
        let edge = self.edge(edge_use.edge).expect("validated cap edge");
        let curve = self.curve(edge.curve).expect("validated cap curve");
        match curve.kind() {
            Curve3Kind::Line => Ok(Segment2::Line(LineSeg2::try_new(
                CurvePoint2::new(start.x.clone(), start.y.clone()),
                CurvePoint2::new(end.x.clone(), end.y.clone()),
            )?)),
            Curve3Kind::CircleArc => {
                let Curve3ExactData::EllipseArc(data) = curve.exact_data() else {
                    unreachable!("circle kind carries ellipse-arc exact data");
                };
                let parameter = match edge_use.direction {
                    Direction::Forward => edge.domain.start(),
                    Direction::Reversed => edge.domain.end(),
                };
                let mut tangent = curve
                    .derivative_at(parameter, 1)?
                    .require_coordinates()?
                    .clone();
                if edge_use.direction == Direction::Reversed {
                    tangent = -tangent;
                }
                let radial_x = &start.x - &data.center.x;
                let radial_y = &start.y - &data.center.y;
                let cross = radial_x * &tangent.0[1] - radial_y * &tangent.0[0];
                let clockwise = match decided_model_order(compare_reals(
                    &cross,
                    &Real::zero(),
                    crate::STRICT_PREDICATES,
                ))? {
                    std::cmp::Ordering::Less => true,
                    std::cmp::Ordering::Greater => false,
                    std::cmp::Ordering::Equal => return Err(GeometryError::InvalidArcSweep),
                };
                Ok(Segment2::Arc(CircularArc2::try_from_center(
                    CurvePoint2::new(start.x.clone(), start.y.clone()),
                    CurvePoint2::new(end.x.clone(), end.y.clone()),
                    CurvePoint2::new(data.center.x, data.center.y),
                    clockwise,
                )?))
            }
            _ => Err(GeometryError::UnsupportedPcurveContour),
        }
    }
}

impl CertifiedCylinderProfile {
    /// Recover the closed disk and ordered world heights of an intact
    /// vertical cylinder. Its unit axis can point either way. A tilted
    /// cylinder has no such product. Keep the full circle as one exact
    /// turn and propagate undecided axis tests and storage failures.
    fn vertical_product(&self) -> Result<Option<CertifiedZPrismProfile>, GeometryError> {
        use crate::reservation::geometry_vec;

        for component in [&self.axis[0], &self.axis[1]] {
            if !real_values_equal(component, &Real::zero()).map_err(build_error_geometry)? {
                return Ok(None);
            }
        }
        let height = |v: &Real| &self.origin.z + &self.axis[2] * v;
        let lower = height(&self.v_min);
        let upper = height(&self.v_max);
        let (z_min, z_max) =
            match decided_model_order(compare_reals(&lower, &upper, crate::STRICT_PREDICATES))? {
                std::cmp::Ordering::Less => (lower, upper),
                std::cmp::Ordering::Greater => (upper, lower),
                std::cmp::Ordering::Equal => return Ok(None),
            };
        let center = CurvePoint2::new(self.origin.x.clone(), self.origin.y.clone());
        let rim = CurvePoint2::new(&self.origin.x + &self.radius, self.origin.y.clone());
        let arc = CircularArc2::try_from_center(rim.clone(), rim, center, false)?;
        let disk = Contour2::try_new(geometry_vec([Segment2::Arc(arc)])?)?;
        let region = CurveRegion2::try_from_native_material_contours(geometry_vec([disk])?)?;
        Ok(Some(CertifiedZPrismProfile {
            region,
            z_min,
            z_max,
        }))
    }
}

impl CertifiedCurveSweepShell {
    /// Rebuild only the data needed for a second strict classification.
    /// Native replay can expand shared expressions in subdivided paths,
    /// reconstructed axes and projected cap vertices. Reduce each scalar
    /// before introducing the section root, while it may still fit a smaller
    /// field. Unrecognized coordinates retain their exact expressions.
    /// Equal controls with unchanged weights preserve the full unit chart.
    /// Recheck line joins with the same traversal and fill rule.
    /// An arc requires a checked copy of the entire original contour.
    /// Propagate a refused copy without retrying a partial section.
    fn reduced_for_classification(&self) -> Result<Self, GeometryError> {
        use crate::reservation::reserved_geometry_buffer;

        use super::compact_sweep_coordinate as reduce;
        let reduce_path = |path: &Curve3| -> Result<Curve3, GeometryError> {
            let Some(net) = path.rational_bezier_geometry() else {
                return Ok(path.clone());
            };
            let controls = crate::reservation::geometry_table(
                net.control_points
                    .iter()
                    .map(|p| Point3::new(reduce(&p.x), reduce(&p.y), reduce(&p.z))),
            )?;
            Curve3::rational_bezier(controls, crate::reservation::copy_slice(net.weights)?)
        };

        let reduce_contour = |contour: &Contour2| -> Result<Contour2, GeometryError> {
            let vertex = |p: &CurvePoint2| CurvePoint2::new(reduce(p.x()), reduce(p.y()));
            let mut lines = reserved_geometry_buffer(contour.segments().len())?;
            for edge in contour.segments() {
                let Segment2::Line(_) = edge else {
                    drop(lines);
                    return resolve_planar_classification(contour.try_clone());
                };
                lines.push(Segment2::Line(LineSeg2::try_new(
                    vertex(edge.start()),
                    vertex(edge.end()),
                )?));
            }
            Ok(Contour2::try_new_with_fill_rule(
                lines,
                contour.fill_rule(),
            )?)
        };
        let path = reduce_path(&self.path)?;
        let u_path = reduce_path(&self.u_path)?;
        let v_path = reduce_path(&self.v_path)?;
        let profile = reduce_contour(&self.profile)?;
        let mut holes = reserved_geometry_buffer(self.holes.len())?;
        for hole in &self.holes {
            holes.push(reduce_contour(hole)?);
        }
        Ok(Self {
            path,
            u_path,
            v_path,
            profile,
            holes,
            area_scale_integral: self.area_scale_integral.clone(),
            progress: self.progress,
        })
    }
}

/// Orders of a point's section parameter against the domain ends, and the
/// point's profile coordinates in that section.
type SweepSection = (
    std::cmp::Ordering,
    std::cmp::Ordering,
    hypercurve::CurvePoint2,
);

/// Section orders and profile point of `point` in a monotone-progress sweep.
///
/// Plane progress is strictly monotone along the path, so the plane through
/// `point` parallel to the caps meets the path exactly once when the point's
/// level lies between the cap levels; `None` means the point is outside that
/// slab. A represented contact keeps the scalar profile projection. A
/// selected contact keeps its root: the profile point is the same root's image
/// on the path's exact control projection into the fixed profile frame.
/// Borrow the spatial controls. Refusal of the projected row or its
/// weight copy aborts the query before evaluating a partial image.
fn monotone_sweep_section(
    sweep: &CertifiedCurveSweepShell,
    point: &Point3,
    start: &Point3,
    end: &Point3,
    u: &Vector3,
    v: &Vector3,
) -> Result<Option<SweepSection>, QueryError> {
    let normal = u.cross(v);
    let level = normal.dot(&Vector3::from(point.clone()));
    // A reflected model keeps its path; its progress then descends.
    let ascending = decided_model_order(compare_reals(
        &normal.dot(&(end - start)),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == std::cmp::Ordering::Greater;
    let order = |cap: &Point3| -> Result<std::cmp::Ordering, QueryError> {
        let order = decided_model_order(compare_reals(
            &level,
            &normal.dot(&Vector3::from(cap.clone())),
            crate::STRICT_PREDICATES,
        ))?;
        Ok(if ascending { order } else { order.reverse() })
    };
    let lower_order = order(start)?;
    let upper_order = order(end)?;
    if lower_order == std::cmp::Ordering::Less || upper_order == std::cmp::Ordering::Greater {
        return Ok(None);
    }
    let path_point = if lower_order == std::cmp::Ordering::Equal {
        start.clone()
    } else if upper_order == std::cmp::Ordering::Equal {
        end.clone()
    } else {
        let section = Surface::plane(point.clone(), u.clone(), v.clone())?;
        let crate::CurveSurfaceIntersection::Points(contacts) =
            section.intersect_curve(&sweep.path)?
        else {
            return Err(GeometryError::UnsupportedIntersection.into());
        };
        // The progress certificate excludes any second contact.
        let [contact] = contacts.as_slice() else {
            return Err(GeometryError::UnsupportedIntersection.into());
        };
        match contact.point.try_coordinates() {
            Some(coordinates) => coordinates.clone(),
            None => {
                let Some(net) = sweep.path.rational_bezier_geometry() else {
                    return Err(GeometryError::UnsupportedSelectedEvaluation.into());
                };
                let projected = crate::reservation::collect_geometry(
                    net.control_points.iter().map(|control| {
                        project_point_to_plane_frame(point, control, u, v)
                            .map_err(build_error_geometry)
                    }),
                )?;
                let weights = crate::reservation::copy_slice(net.weights)?;
                let image = Curve2::try_from(
                    RationalBezier2::try_new(projected, weights).map_err(GeometryError::from)?,
                )
                .map_err(crate::GeometryError::from)?;
                let profile_point = image
                    .point_at(contact.parameter.curve_parameter())
                    .map_err(GeometryError::from)?;
                return Ok(Some((lower_order, upper_order, profile_point)));
            }
        }
    };
    let profile_point =
        project_point_to_plane_frame(point, &path_point, u, v).map_err(build_error_geometry)?;
    Ok(Some((lower_order, upper_order, profile_point.into())))
}

/// Exercise the reduced-query fallback directly, including the defensive
/// arc branch. This synthetic section does not assert sweep admission for
/// circular walls. No line prefix may replace the semicircle.
#[cfg(test)]
#[test]
fn transform_storage_reduced_section() {
    use crate::reservation::with_refused_layout;
    let a = CurvePoint2::from_values(-1, 0);
    let b = CurvePoint2::from_values(1, 0);
    let profile = Contour2::try_new_with_fill_rule(
        vec![
            Segment2::Line(LineSeg2::try_new(a.clone(), b.clone()).unwrap()),
            Segment2::Arc(
                CircularArc2::try_from_center(b, a, CurvePoint2::from_values(0, 0), true).unwrap(),
            ),
        ],
        hypercurve::FillRule::EvenOdd,
    )
    .unwrap();
    let axis = |x: i32, y: i32| {
        Curve3::rational_bezier(
            vec![Point3::new(x.into(), y.into(), 0.into()); 3],
            vec![Real::one(); 3],
        )
        .unwrap()
    };
    let sweep = CertifiedCurveSweepShell {
        profile,
        holes: Vec::new(),
        path: Curve3::rational_bezier(
            [0, 1, 4]
                .map(|z| Point3::new(0.into(), 0.into(), z.into()))
                .to_vec(),
            vec![Real::one(); 3],
        )
        .unwrap(),
        u_path: axis(1, 0),
        v_path: axis(0, 1),
        area_scale_integral: Real::one(),
        progress: SweepProgress::Monotone,
    };
    let retry = || sweep.reduced_for_classification();
    let exhausted = GeometryError::Numeric(hyperreal::Problem::Exhausted);
    for skip in 0..3 {
        assert_eq!(
            with_refused_layout::<Point3, _>(Some(3), skip, retry).unwrap_err(),
            exhausted
        );
        assert_eq!(
            with_refused_layout::<Real, _>(Some(3), skip, retry).unwrap_err(),
            exhausted
        );
    }
    let section = retry().unwrap();
    assert_eq!(section.profile.fill_rule(), hypercurve::FillRule::EvenOdd);
    assert_eq!(section.profile.segments(), sweep.profile.segments());
    assert_eq!(
        section.path.end().unwrap(),
        Point3::new(0.into(), 0.into(), 4.into())
    );
}

/// The section z = 3 selects the root of t³ + t − 1. Its left wall
/// x = 3t² lies strictly between 1 and 2. Refusing the profile image
/// must stop classification without losing the next exact query.
#[cfg(test)]
#[test]
fn selected_sweep_projection_retry() {
    use crate::reservation::with_refused_layout;
    let path = Curve3::rational_bezier(
        [(0, 0), (0, 1), (1, 2), (3, 6)]
            .map(|(x, z)| Point3::new(x.into(), 0.into(), z.into()))
            .to_vec(),
        vec![Real::one(); 4],
    )
    .unwrap();
    let square = [(0, 0), (2, 0), (2, 2), (0, 2)].map(|(x, y)| Point2::new(x.into(), y.into()));
    let (model, solid) =
        crate::construction::sweep_curve(&square, Vector3::x(), Vector3::y(), path).unwrap();
    let classify = |x: i32| model.classify_point(solid, &Point3::new(x.into(), 1.into(), 3.into()));
    let retry = || classify(2);
    let exhausted = QueryError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted));
    // Plane intersection reserves one point row and two scalar rows
    // before the selected section projects its own controls and weights.
    for skip in 0..2 {
        assert_eq!(
            with_refused_layout::<CurvePoint2, _>(Some(4), skip, retry).unwrap_err(),
            exhausted
        );
    }
    for skip in 0..3 {
        assert_eq!(
            with_refused_layout::<Real, _>(Some(4), skip, retry).unwrap_err(),
            exhausted
        );
    }
    assert_eq!(retry().unwrap(), SolidPointLocation::Inside);
    assert_eq!(classify(1).unwrap(), SolidPointLocation::Outside);
    #[cfg(feature = "dispatch-trace")]
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        use hyperreal::dispatch_trace;
        hypercurve::evaluate_under(policy, || {
            dispatch_trace::reset();
            assert_eq!(
                dispatch_trace::with_recording(retry).unwrap(),
                SolidPointLocation::Inside
            );
            assert_eq!(
                dispatch_trace::take_trace().path_count(
                    "hyperlimit",
                    "compare_reals",
                    "exact-rational"
                ),
                56
            );
        })
        .certified()
        .unwrap();
    }
}

/// A tilted cylinder has no vertical product. On a downward unit axis,
/// z = 8 − v reverses the parameter interval. Refuse both disk arrays
/// before checking the recovered footprint and its translated heights.
#[cfg(test)]
#[test]
fn vertical_disk_storage_retry() {
    use crate::reservation::with_refused_layout;
    let mut cylinder = CertifiedCylinderProfile {
        origin: Point3::new(3.into(), 4.into(), 8.into()),
        radius: 2.into(),
        axis: Vector3::x(),
        v_min: 1.into(),
        v_max: 5.into(),
    };
    assert!(cylinder.vertical_product().unwrap().is_none());
    cylinder.axis = -Vector3::z();
    let recover = || cylinder.vertical_product();
    for attempt in [
        with_refused_layout::<Segment2, _>(Some(1), 0, recover),
        with_refused_layout::<Contour2, _>(Some(1), 0, recover),
    ] {
        assert!(matches!(
            attempt,
            Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        ));
    }
    let disk = recover().unwrap().unwrap();
    assert_eq!((disk.z_min, disk.z_max), (3.into(), 7.into()));
    for (x, expected) in [
        (3, RegionPointLocation::Inside),
        (1, RegionPointLocation::Boundary),
        (6, RegionPointLocation::Outside),
    ] {
        let point = CurvePoint2::from_values(x, 4).into();
        assert_eq!(disk.region.classify_point(&point).unwrap(), expected);
    }
}
