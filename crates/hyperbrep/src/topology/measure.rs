//! Exact model measure operations.

use crate::reservation::{
    append_geometry, collect_geometry, geometry_vec, reserved_geometry_buffer,
};
use crate::topology::*;
use std::cmp::Ordering;

impl ArenaModel {
    /// Integrate a supported face on its exact carrier and retained trim.
    ///
    /// Use analytic whole-surface and latitude formulas, oriented boundary
    /// integrals or a proved patch Jacobian. A circular revolution requires
    /// a meridian or a flat sweep with monotone radius. Unavailable integrals,
    /// failed arithmetic and undecided predicates propagate as query errors.
    /// On a rectangular cone chart adjacent restrictions of the same ruled
    /// side can rejoin for integration. The original seam uses stay split.
    /// A refused contour or reassembly buffer gives numeric exhaustion.
    pub fn face_area(&self, id: FaceId) -> Result<Real, QueryError> {
        crate::context::strict(|| {
            let face = self.face(id).ok_or(QueryError::InvalidReference {
                kind: EntityKind::Face,
                index: id.index(),
            })?;
            let surface = self
                .surface(face.surface)
                .expect("validated face surface ID");
            if matches!(
                surface.kind(),
                SurfaceKind::RationalBezier | SurfaceKind::Nurbs
            ) {
                let outer = face.outer().ok_or(GeometryError::UnsupportedMeasurement)?;
                let parameter_area = self.trim_double_area(face, outer)?;
                if let Some(image) = surface.affine_tensor_image()?
                    && let Some(area) = image.trim_area(&parameter_area)?
                {
                    return Ok(area);
                }
                // For a nonlinear planar chart try the exact Green integral.
                return surface
                    .planar_tensor_area(&self.face_graph_trims(face)?)?
                    .ok_or(GeometryError::UnsupportedMeasurement)
                    .map_err(QueryError::from);
            }
            if let SurfaceExactData::Sphere { radius, .. } = surface.exact_data() {
                if face.is_whole_surface() {
                    return Ok(Real::from(4) * Real::pi() * &radius * radius);
                }
                let outer = face.outer().ok_or(GeometryError::UnsupportedMeasurement)?;
                if let [upper_wire] = face.inner() {
                    let lower = self
                        .pcurve(
                            self.edge_use(self.wire(outer).expect("validated wire").edge_uses[0])
                                .expect("validated use")
                                .pcurve,
                        )
                        .expect("validated pcurve")
                        .line_segment()
                        .ok_or(GeometryError::UnsupportedPcurveContour)?
                        .start()
                        .y()
                        .clone();
                    let upper = self
                        .pcurve(
                            self.edge_use(
                                self.wire(*upper_wire).expect("validated wire").edge_uses[0],
                            )
                            .expect("validated use")
                            .pcurve,
                        )
                        .expect("validated pcurve")
                        .line_segment()
                        .ok_or(GeometryError::UnsupportedPcurveContour)?
                        .start()
                        .y()
                        .clone();
                    return Ok(Real::tau() * &radius * radius * (upper.sin() - lower.sin()));
                }
                let wire = self.wire(outer).expect("validated spherical face wire");
                let mut latitude_cap = true;
                for edge_use in &wire.edge_uses {
                    let edge_use = self.edge_use(*edge_use).expect("validated spherical use");
                    let line = self
                        .pcurve(edge_use.pcurve)
                        .expect("validated spherical pcurve")
                        .line_segment()
                        .ok_or(GeometryError::UnsupportedPcurveContour)?;
                    if !real_values_equal(line.start().y(), line.end().y())
                        .map_err(build_error_geometry)?
                    {
                        latitude_cap = false;
                        break;
                    }
                }
                if !latitude_cap {
                    return Ok(self.signed_sphere_wire_area(outer, &radius)?.abs());
                }
                let first_use = self
                    .edge_use(wire.edge_uses[0])
                    .expect("validated spherical edge use");
                let pcurve = self
                    .pcurve(first_use.pcurve)
                    .expect("validated spherical pcurve");
                let line = pcurve
                    .line_segment()
                    .ok_or(GeometryError::UnsupportedMeasurement)?;
                let increasing = decided_model_order(compare_reals(
                    line.end().x(),
                    line.start().x(),
                    crate::STRICT_PREDICATES,
                ))? == std::cmp::Ordering::Greater;
                let upper = match face.orientation {
                    Orientation::Forward => increasing,
                    Orientation::Reversed => !increasing,
                };
                let sine = line.start().y().clone().sin();
                let height_factor = if upper {
                    Real::one() - sine
                } else {
                    Real::one() + sine
                };
                return Ok(Real::from(2) * Real::pi() * &radius * radius * height_factor);
            }
            let outer = face.outer().ok_or(GeometryError::UnsupportedMeasurement)?;
            if let SurfaceExactData::Torus {
                major_radius,
                minor_radius,
                ..
            } = surface.exact_data()
            {
                let magnitude = |wire| -> Result<Real, GeometryError> {
                    let signed = self.signed_torus_wire_area(wire, &major_radius, &minor_radius)?;
                    Ok(area_magnitude(signed))
                };
                let mut area = magnitude(outer)?;
                for inner in face.inner() {
                    area -= magnitude(*inner)?;
                }
                return Ok(area);
            }
            if let SurfaceExactData::Cone { semi_angle, .. } = surface.exact_data() {
                let mut area = area_magnitude(self.signed_cone_wire_area(outer, &semi_angle)?);
                for inner in face.inner() {
                    area -= area_magnitude(self.signed_cone_wire_area(*inner, &semi_angle)?);
                }
                return Ok(area);
            }
            if let SurfaceExactData::Revolution {
                profile,
                axis_origin,
                axis,
            } = surface.exact_data()
            {
                if !face.inner().is_empty() {
                    return Err(GeometryError::UnsupportedMeasurement.into());
                }
                let profile = Curve3::from_exact_data(*profile)?;
                let wire = self.wire(outer).expect("validated revolution face wire");
                if wire.edge_uses.len() != 4 {
                    return Err(GeometryError::UnsupportedMeasurement.into());
                }
                let mut u_values = Vec::with_capacity(2);
                let mut v_values = Vec::with_capacity(2);
                for use_id in &wire.edge_uses {
                    let pcurve = self
                        .pcurve(
                            self.edge_use(*use_id)
                                .expect("validated revolution edge use")
                                .pcurve,
                        )
                        .expect("validated revolution pcurve");
                    let segment = pcurve
                        .line_segment()
                        .ok_or(GeometryError::UnsupportedMeasurement)?;
                    if !real_values_equal(segment.start().x(), segment.end().x())
                        .map_err(build_error_geometry)?
                        && !real_values_equal(segment.start().y(), segment.end().y())
                            .map_err(build_error_geometry)?
                    {
                        return Err(GeometryError::UnsupportedMeasurement.into());
                    }
                    insert_sorted_real(&mut u_values, segment.start().x())
                        .map_err(build_error_geometry)?;
                    insert_sorted_real(&mut u_values, segment.end().x())
                        .map_err(build_error_geometry)?;
                    insert_sorted_real(&mut v_values, segment.start().y())
                        .map_err(build_error_geometry)?;
                    insert_sorted_real(&mut v_values, segment.end().y())
                        .map_err(build_error_geometry)?;
                }
                if u_values.len() != 2 || v_values.len() != 2 {
                    return Err(GeometryError::UnsupportedMeasurement.into());
                }
                let profile = profile.subcurve(&v_values[0], &v_values[1])?;
                let radial_at = |point: &Point3| {
                    let relative = point - &axis_origin;
                    let axial = axis.dot(&relative);
                    relative - axis.clone() * axial
                };
                let angular_span = &u_values[1] - &u_values[0];
                let line_image_area = || -> Result<Real, QueryError> {
                    let start = profile.evaluate_real(profile.domain().represented_start()?)?;
                    let end = profile.evaluate_real(profile.domain().represented_end()?)?;
                    let start_radial = radial_at(&start);
                    let end_radial = radial_at(&end);
                    if decided_model_order(compare_reals(
                        &start_radial.cross(&end_radial).norm_squared(),
                        &Real::zero(),
                        crate::STRICT_PREDICATES,
                    ))? != std::cmp::Ordering::Equal
                        || decided_model_order(compare_reals(
                            &start_radial.dot(&end_radial),
                            &Real::zero(),
                            crate::STRICT_PREDICATES,
                        ))? != std::cmp::Ordering::Greater
                    {
                        return Err(GeometryError::UnsupportedMeasurement.into());
                    }
                    let start_radius = start_radial
                        .norm_squared()
                        .sqrt()
                        .map_err(GeometryError::Numeric)?;
                    let end_radius = end_radial
                        .norm_squared()
                        .sqrt()
                        .map_err(GeometryError::Numeric)?;
                    let profile_length = (&end - &start)
                        .norm_squared()
                        .sqrt()
                        .map_err(GeometryError::Numeric)?;
                    (angular_span.clone() * profile_length * (start_radius + end_radius)
                        / Real::from(2))
                    .map_err(GeometryError::Numeric)
                    .map_err(QueryError::from)
                };
                return match profile.exact_data() {
                    Curve3ExactData::Line(_) => line_image_area(),
                    Curve3ExactData::RationalBezier { .. } | Curve3ExactData::Nurbs { .. }
                        if certified_monotone_line_curve_image(&profile)
                            .map_err(build_error_geometry)? =>
                    {
                        line_image_area()
                    }
                    Curve3ExactData::EllipseArc(data) if data.circle => {
                        let start_point =
                            profile.evaluate_real(profile.domain().represented_start()?)?;
                        let start_radial = radial_at(&start_point);
                        let normal = data.x.cross(&data.y);
                        let center = &data.center - &axis_origin;
                        let alignment = normal.dot(&axis);
                        if decided_model_order(compare_reals(
                            &alignment,
                            &Real::zero(),
                            crate::STRICT_PREDICATES,
                        ))? != Ordering::Equal
                        {
                            // A unit normal parallel to the unit axis gives a
                            // flat patch. Other oblique planes need the full
                            // surface Jacobian, including angular drift.
                            if decided_model_order(compare_reals(
                                &alignment.abs(),
                                &Real::one(),
                                crate::STRICT_PREDICATES,
                            ))? != Ordering::Equal
                            {
                                return Err(GeometryError::UnsupportedMeasurement.into());
                            }
                            let end = profile.evaluate_real(profile.domain().represented_end()?)?;
                            return flat_circular_revolution_area(
                                &start_radial,
                                &radial_at(&end),
                                &radial_at(&data.center),
                                &normal,
                                &(&v_values[1] - &v_values[0]),
                                &angular_span,
                            );
                        }
                        // Parallelism with the axis does not put the axis in
                        // the circle plane. Only a true meridian has constant
                        // radial direction over an axis-clear trim.
                        if decided_model_order(compare_reals(
                            &normal.dot(&center),
                            &Real::zero(),
                            crate::STRICT_PREDICATES,
                        ))? != Ordering::Equal
                        {
                            return Err(GeometryError::UnsupportedMeasurement.into());
                        }
                        let start_radius = start_radial
                            .norm_squared()
                            .sqrt()
                            .map_err(GeometryError::Numeric)?;
                        let radial_unit =
                            (start_radial / &start_radius).map_err(GeometryError::Numeric)?;
                        let center_radial = radial_unit.dot(&radial_at(&data.center));
                        if decided_model_order(compare_reals(
                            &center_radial,
                            &data.x_radius,
                            crate::STRICT_PREDICATES,
                        ))? == Ordering::Less
                            && !profile.is_strictly_off_axis(&axis_origin, &axis)?
                        {
                            return Err(GeometryError::UnsupportedMeasurement.into());
                        }
                        let x_radial = radial_unit.dot(&data.x);
                        let y_radial = radial_unit.dot(&data.y);
                        let start_angle = &data.angle_at_start
                            + Real::from(data.direction)
                                * (profile.domain().represented_start()? - &data.domain_start);
                        let end_angle = &data.angle_at_start
                            + Real::from(data.direction)
                                * (profile.domain().represented_end()? - &data.domain_start);
                        let direction = Real::from(data.direction);
                        let integral_cos =
                            &direction * (end_angle.clone().sin() - start_angle.clone().sin());
                        let integral_sin =
                            direction * (start_angle.clone().cos() - end_angle.clone().cos());
                        let parameter_span = profile.domain().represented_end()?
                            - profile.domain().represented_start()?;
                        let radial_integral = center_radial * parameter_span
                            + &data.x_radius * (x_radial * integral_cos + y_radial * integral_sin);
                        Ok(angular_span * data.x_radius * radial_integral)
                    }
                    _ => Err(GeometryError::UnsupportedMeasurement.into()),
                };
            }
            if let SurfaceExactData::Plane { origin, u, v } = surface.exact_data()
                && let Some(area) = self.analytic_planar_face_area(face, &origin, &u, &v)?
            {
                return Ok(area);
            }
            let parameter_area = self.trim_double_area(face, outer)?;
            let surface_scale = match surface.exact_data() {
                SurfaceExactData::Plane { u, v, .. } => u
                    .cross(&v)
                    .norm_squared()
                    .sqrt()
                    .map_err(GeometryError::Numeric)?,
                SurfaceExactData::Cylinder { radius, .. } => radius,
                SurfaceExactData::Extrusion { profile, direction } => {
                    let profile = Curve3::from_exact_data(*profile)?;
                    return self.extrusion_face_area(
                        face,
                        outer,
                        &profile,
                        &direction,
                        &parameter_area,
                    );
                }
                _ => return Err(GeometryError::UnsupportedMeasurement.into()),
            };
            let double_area = parameter_area * surface_scale;
            (double_area / Real::from(2))
                .map_err(GeometryError::Numeric)
                .map_err(QueryError::from)
        })
    }

    /// Subtract the magnitudes of the inner wire integrals from the
    /// outer one in native parameters. Keep the doubled area until the
    /// surface scale is known. Propagate any unavailable contour integral.
    fn trim_double_area(&self, face: &Face, outer: WireId) -> Result<Real, GeometryError> {
        let mut parameter_area = area_magnitude(self.signed_model_wire_double_area(outer)?);
        for inner in face.inner() {
            parameter_area -= area_magnitude(self.signed_model_wire_double_area(*inner)?);
        }
        Ok(parameter_area)
    }

    /// Apply the constant area factor to the doubled trim area when known.
    /// Otherwise require a hole-free parameter rectangle and a certified
    /// monotone profile image. Its end displacement crossed with the extrusion
    /// displacement gives the swept area. Other profiles require an integral.
    pub(in crate::topology) fn extrusion_face_area(
        &self,
        face: &Face,
        outer: WireId,
        profile: &Curve3,
        direction: &Vector3,
        parameter_double_area: &Real,
    ) -> Result<Real, QueryError> {
        if let Some(scale) =
            extrusion_constant_area_scale(profile, direction).map_err(build_error_geometry)?
        {
            return (parameter_double_area * scale / Real::from(2))
                .map_err(GeometryError::Numeric)
                .map_err(QueryError::from);
        }
        if !face.inner().is_empty()
            || !(certified_monotone_line_curve_image(profile).map_err(build_error_geometry)?
                || certified_monotone_planar_extrusion_image(profile, direction)
                    .map_err(build_error_geometry)?)
        {
            return Err(GeometryError::UnsupportedMeasurement.into());
        }
        let Some((u_min, u_max, v_min, v_max)) = self.axis_aligned_parameter_rectangle(outer)?
        else {
            return Err(GeometryError::UnsupportedMeasurement.into());
        };
        let rectangle_double_area = Real::from(2) * (&u_max - &u_min) * (&v_max - &v_min);
        if !real_values_equal(parameter_double_area, &rectangle_double_area)
            .map_err(build_error_geometry)?
            || !profile.domain().contains_real(&u_min)?
            || !profile.domain().contains_real(&u_max)?
        {
            return Err(GeometryError::UnsupportedMeasurement.into());
        }
        let restricted = profile.subcurve(&u_min, &u_max)?;
        let start = restricted.evaluate_real(restricted.domain().represented_start()?)?;
        let end = restricted.evaluate_real(restricted.domain().represented_end()?)?;
        let swept_area = (&end - &start)
            .cross(direction)
            .norm_squared()
            .sqrt()
            .map_err(GeometryError::Numeric)?
            * (v_max - v_min);
        Ok(swept_area)
    }

    /// Read the ordered u and v bounds of four nonconstant iso segments
    /// in a validated simple wire. Other layouts give `None`. Propagate
    /// undecided coordinate equality or ordering.
    pub(in crate::topology) fn axis_aligned_parameter_rectangle(
        &self,
        wire: WireId,
    ) -> Result<Option<(Real, Real, Real, Real)>, GeometryError> {
        let wire = self.wire(wire).expect("validated wire ID");
        if wire.edge_uses.len() != 4 {
            return Ok(None);
        }
        let mut u_values = Vec::with_capacity(2);
        let mut v_values = Vec::with_capacity(2);
        for edge_use in &wire.edge_uses {
            let edge_use = self.edge_use(*edge_use).expect("validated edge-use ID");
            let pcurve = self.pcurve(edge_use.pcurve).expect("validated pcurve ID");
            let Some(line) = pcurve.line_segment() else {
                return Ok(None);
            };
            let constant_u = real_values_equal(line.start().x(), line.end().x())
                .map_err(build_error_geometry)?;
            let constant_v = real_values_equal(line.start().y(), line.end().y())
                .map_err(build_error_geometry)?;
            if constant_u == constant_v {
                return Ok(None);
            }
            insert_sorted_real(&mut u_values, line.start().x()).map_err(build_error_geometry)?;
            insert_sorted_real(&mut u_values, line.end().x()).map_err(build_error_geometry)?;
            insert_sorted_real(&mut v_values, line.start().y()).map_err(build_error_geometry)?;
            insert_sorted_real(&mut v_values, line.end().y()).map_err(build_error_geometry)?;
        }
        if u_values.len() != 2 || v_values.len() != 2 {
            return Ok(None);
        }
        Ok(Some((
            u_values.remove(0),
            u_values.remove(0),
            v_values.remove(0),
            v_values.remove(0),
        )))
    }

    /// Integrate lines and at least one conic by their directed spatial
    /// area vectors. Center each closed sum near its conic and subtract
    /// holes by magnitude. Return `None` for polygons, selected endpoints
    /// without scalar views and other carriers so chart integration can run.
    fn analytic_planar_face_area(
        &self,
        face: &Face,
        origin: &Point3,
        u: &Vector3,
        v: &Vector3,
    ) -> Result<Option<Real>, GeometryError> {
        let wires = || face.outer().into_iter().chain(face.inner().iter().copied());
        let mut has_arc = false;
        for wire in wires() {
            for use_id in &self.wire(wire).expect("validated wire").edge_uses {
                let edge_use = self.edge_use(*use_id).expect("validated use");
                let edge = self.edge(edge_use.edge).expect("validated edge");
                if edge.domain.start().try_real().is_none()
                    || edge.domain.end().try_real().is_none()
                {
                    return Ok(None);
                }
                match self.curve(edge.curve).expect("validated curve").kind() {
                    Curve3Kind::Line => {}
                    Curve3Kind::CircleArc | Curve3Kind::EllipseArc => has_arc = true,
                    _ => return Ok(None),
                }
            }
        }
        // Pure polygons keep the existing native exact product-sum path.
        if !has_arc {
            return Ok(None);
        }
        let normal = u.cross(v).normalize().map_err(GeometryError::Numeric)?;
        let mut area = Real::zero();
        for (index, wire) in wires().enumerate() {
            let edge_uses = &self.wire(wire).expect("validated wire").edge_uses;
            // A closed line integral is translation invariant. Centering it
            // on a retained conic avoids introducing large translated endpoint
            // terms that must cancel again after subdivision and replay.
            let origin = edge_uses
                .iter()
                .find_map(|use_id| {
                    let edge_use = self.edge_use(*use_id).expect("validated use");
                    let edge = self.edge(edge_use.edge).expect("validated edge");
                    self.curve(edge.curve)
                        .expect("validated curve")
                        .analytic_area_origin()
                })
                .unwrap_or(origin);
            let mut doubled = Real::zero();
            for use_id in edge_uses {
                let edge_use = self.edge_use(*use_id).expect("validated use");
                let edge = self.edge(edge_use.edge).expect("validated edge");
                let contribution = self
                    .curve(edge.curve)
                    .expect("validated curve")
                    .analytic_area_vector(
                        edge.domain.represented_start()?,
                        edge.domain.represented_end()?,
                        origin,
                    )?
                    .ok_or(GeometryError::UnsupportedMeasurement)?
                    .dot(&normal);
                match edge_use.direction {
                    Direction::Forward => doubled += contribution,
                    Direction::Reversed => doubled -= contribution,
                }
            }
            let magnitude = area_magnitude(doubled);
            if index == 0 {
                area += magnitude;
            } else {
                area -= magnitude;
            }
        }
        Ok(Some(
            (area / Real::from(2)).map_err(GeometryError::Numeric)?,
        ))
    }

    /// Preserve traversal when computing twice the signed chart area.
    /// Retry a contour representation failure through the retained curve
    /// path. Propagate undecided or unavailable integrals.
    pub(in crate::topology) fn signed_model_wire_double_area(
        &self,
        wire: WireId,
    ) -> Result<Real, GeometryError> {
        match self.signed_wire_double_area(wire) {
            Ok(area) => Ok(area),
            Err(GeometryError::UnsupportedPcurveContour) => {
                let area = crate::error::classified(
                    self.build_model_wire_curve_path(wire)?
                        .boundary_loop()
                        .map_err(GeometryError::from)?
                        .signed_area(),
                )
                .map_err(GeometryError::from)?;
                let area = resolve_planar_classification(area)?
                    .ok_or(GeometryError::UnsupportedMeasurement)?;
                Ok(Real::from(2) * area)
            }
            Err(error) => Err(error),
        }
    }

    /// Measure material using the admitted shell certificate and its
    /// declared cavities. Use analytic primitives and cuts, profile moments,
    /// tensor integrals, or Jacobian-scaled sections as applicable. Ordinary
    /// planar shells contribute oriented boundary sums. A missing exact
    /// integral yields a typed failure even on a valid solid. Tensor caps
    /// require closed paths. Propagate denied planar work and refused
    /// trim buffers before returning a volume, including for holes.
    pub fn solid_volume(&self, id: SolidId) -> Result<Real, QueryError> {
        crate::context::strict(|| {
            let solid = self.solid(id).ok_or(QueryError::InvalidReference {
                kind: EntityKind::Solid,
                index: id.index(),
            })?;
            if let Some(cylinder) = &self.data.certified_cylinders[id.index()] {
                let volume = Real::pi()
                    * &cylinder.radius
                    * &cylinder.radius
                    * (&cylinder.v_max - &cylinder.v_min);
                let Some(subtraction) = &cylinder.sphere_subtraction else {
                    return Ok(volume);
                };
                let excluded = match subtraction {
                    CertifiedCylinderSphereSubtraction::Void { radius, .. } => {
                        sphere_volume(radius)?
                    }
                    CertifiedCylinderSphereSubtraction::Component {
                        center,
                        radius,
                        side,
                    } => {
                        let center_parameter = (center - &cylinder.origin).dot(&cylinder.axis);
                        let antiderivative = |height: &Real| -> Result<Real, GeometryError> {
                            let cubic = (height * height * height / Real::from(3))
                                .map_err(GeometryError::Numeric)?;
                            Ok(Real::pi() * (radius * radius * height - cubic))
                        };
                        match side {
                            CertifiedCylinderSphereComponentSide::Lower => {
                                let upper = &cylinder.v_max - &center_parameter;
                                antiderivative(&upper)? - antiderivative(&-radius.clone())?
                            }
                            CertifiedCylinderSphereComponentSide::Upper => {
                                let lower = &cylinder.v_min - &center_parameter;
                                antiderivative(radius)? - antiderivative(&lower)?
                            }
                        }
                    }
                };
                return Ok(volume - excluded);
            }
            if let Some(sphere) = &self.data.certified_spheres[id.index()] {
                if let CertifiedSphereRegion::Axial(clip) = &sphere.region {
                    let antiderivative = |height: &Real| -> Result<Real, GeometryError> {
                        let cubic = (height * height * height / Real::from(3))
                            .map_err(GeometryError::Numeric)?;
                        Ok(Real::pi() * (&sphere.radius * &sphere.radius * height - cubic))
                    };
                    return Ok(antiderivative(&clip.max)? - antiderivative(&clip.min)?);
                }
                if let CertifiedSphereRegion::Radial(clip) = &sphere.region {
                    let axial_half_height = (&sphere.radius * &sphere.radius
                        - &clip.radius * &clip.radius)
                        .sqrt()
                        .map_err(GeometryError::Numeric)?;
                    let axial_cubic = &axial_half_height * &axial_half_height * axial_half_height;
                    let retained_cubic = match clip.side {
                        CertifiedSphereRadialSide::Inside => {
                            &sphere.radius * &sphere.radius * &sphere.radius - axial_cubic
                        }
                        CertifiedSphereRadialSide::Outside => axial_cubic,
                    };
                    return (Real::from(4) * Real::pi() * retained_cubic / Real::from(3))
                        .map_err(GeometryError::Numeric)
                        .map_err(QueryError::from);
                }
                if let CertifiedSphereRegion::FiniteCylinder(region) = &sphere.region {
                    let cylinder_volume = Real::pi()
                        * &region.radius
                        * &region.radius
                        * (&region.v_max - &region.v_min);
                    let sphere_volume = sphere_volume(&sphere.radius)?;
                    let overlap = sphere_finite_cylinder_overlap_volume(sphere, region)?;
                    return Ok(match region.operation {
                        CertifiedSphereFiniteCylinderOperation::Union => {
                            sphere_volume + cylinder_volume - overlap
                        }
                        CertifiedSphereFiniteCylinderOperation::Intersection => overlap,
                        CertifiedSphereFiniteCylinderOperation::Difference => {
                            sphere_volume - overlap
                        }
                    });
                }
                let mut volume = sphere_volume(&sphere.radius)?;
                for void in &sphere.voids {
                    volume -= match void {
                        CertifiedSphereVoid::Sphere { radius, .. } => sphere_volume(radius)?,
                        CertifiedSphereVoid::Cylinder(slot) => {
                            let [cylinder] = slot.as_ref();
                            Real::pi()
                                * &cylinder.radius
                                * &cylinder.radius
                                * (&cylinder.v_max - &cylinder.v_min)
                        }
                    };
                }
                return Ok(volume);
            }
            if let Some(pair) = &self.data.certified_sphere_pairs[id.index()] {
                let first_volume = sphere_volume(&pair.first_radius)?;
                let second_volume = sphere_volume(&pair.second_radius)?;
                let overlap = sphere_pair_intersection_volume(pair)?;
                return Ok(match pair.kind {
                    CertifiedSpherePairKind::Union => first_volume + second_volume - overlap,
                    CertifiedSpherePairKind::Intersection => overlap,
                    CertifiedSpherePairKind::Difference => first_volume - overlap,
                });
            }
            if let Some(torus) = &self.data.certified_tori[id.index()] {
                return match &torus.region {
                    CertifiedTorusRegion::Whole => Ok(Real::from(2)
                        * Real::pi()
                        * Real::pi()
                        * &torus.major_radius
                        * &torus.minor_radius
                        * &torus.minor_radius),
                    CertifiedTorusRegion::Axial { min, max }
                    | CertifiedTorusRegion::SectorBand { min, max, .. } => {
                        let antiderivative = |height: &Real| -> Result<Real, GeometryError> {
                            // Normalize before taking the square root. The
                            // dimensionless disk segment is invariant under a
                            // similarity, avoiding newly mixed radicals in a
                            // scaled body's exact volume certificate.
                            let normalized =
                                (height / &torus.minor_radius).map_err(GeometryError::Numeric)?;
                            let normalized =
                                normalized.compact_quadratic_tower().unwrap_or(normalized);
                            let radial = (Real::one() - &normalized * &normalized)
                                .sqrt()
                                .map_err(GeometryError::Numeric)?;
                            let angle =
                                normalized.clone().asin().map_err(GeometryError::Numeric)?;
                            Ok(Real::from(2)
                                * Real::pi()
                                * &torus.major_radius
                                * &torus.minor_radius
                                * &torus.minor_radius
                                * (normalized * radial + angle))
                        };
                        let volume = antiderivative(max)? - antiderivative(min)?;
                        if let CertifiedTorusRegion::SectorBand { angular, .. } = &torus.region {
                            (volume * &angular.sweep / Real::tau())
                                .map_err(GeometryError::Numeric)
                                .map_err(QueryError::from)
                        } else {
                            Ok(volume)
                        }
                    }
                    CertifiedTorusRegion::LongitudinalHalf { .. } => Ok(Real::pi()
                        * Real::pi()
                        * &torus.major_radius
                        * &torus.minor_radius
                        * &torus.minor_radius),
                };
            }
            if let Some(frustum) = &self.data.certified_cone_frustums[id.index()] {
                let sine = frustum.semi_angle.clone().sin();
                let cosine = frustum.semi_angle.clone().cos();
                let min_radius = &frustum.v_min * &sine;
                let max_radius = &frustum.v_max * sine;
                let height = (&frustum.v_max - &frustum.v_min) * cosine;
                let volume = (Real::pi()
                    * height
                    * (&min_radius * &min_radius
                        + &min_radius * &max_radius
                        + &max_radius * &max_radius)
                    / Real::from(3))
                .map_err(GeometryError::Numeric)
                .map_err(QueryError::from)?;
                return match &frustum.region {
                    CertifiedConeFrustumRegion::Whole => Ok(volume),
                    CertifiedConeFrustumRegion::LongitudinalHalf { .. } => (volume / Real::from(2))
                        .map_err(GeometryError::Numeric)
                        .map_err(QueryError::from),
                    CertifiedConeFrustumRegion::Sector(angular) => (volume * &angular.sweep
                        / Real::tau())
                    .map_err(GeometryError::Numeric)
                    .map_err(QueryError::from),
                };
            }
            if let Some(revolution) = &self.data.certified_revolutions[id.index()] {
                let mut first_moment = revolution
                    .profile
                    .signed_x_first_moment()?
                    .ok_or(GeometryError::UnsupportedMeasurement)?;
                for void in &revolution.voids {
                    first_moment -= void
                        .signed_x_first_moment()?
                        .ok_or(GeometryError::UnsupportedMeasurement)?;
                }
                return Ok(Real::from(2) * Real::pi() * first_moment);
            }
            if let Some(graph) = &self.data.certified_tensor_graphs[id.index()] {
                // The top face's oriented UV boundary segments.
                let solid = self.solid(id).expect("validated solid ID");
                let mut loops = Vec::new();
                for face_id in &self.shell(solid.outer).expect("validated shell ID").faces {
                    let face = self.face(*face_id).expect("validated face ID");
                    if self
                        .surface(face.surface)
                        .expect("validated surface")
                        .kind()
                        != SurfaceKind::RationalBezier
                    {
                        continue;
                    }
                    append_geometry(&mut loops, self.face_graph_trims(face)?)?;
                }
                let frame = (&graph.origin, &graph.u, &graph.v, &graph.direction);
                let mut volume = graph
                    .top
                    .tensor_graph_volume(frame, &loops)?
                    .ok_or(GeometryError::UnsupportedMeasurement)?;
                // Each cap adds |det(u, v, d)| * height * its region's area in
                // base coordinates: the exact cap-frame area times |det M|,
                // where M carries cap-frame coordinates to base coordinates.
                let determinant = graph.u.dot(&graph.v.cross(&graph.direction));
                let a_form = graph.v.cross(&graph.direction);
                let b_form = graph.direction.cross(&graph.u);
                for cap in &graph.caps {
                    // The cap region's area is its outer area minus its holes.
                    let mut area = tensor_cap_area(&cap.boundary)?;
                    for hole in &cap.holes {
                        area -= tensor_cap_area(hole)?;
                    }
                    let map = |form: &Vector3, axis: &Vector3| {
                        (axis.dot(form) / &determinant).map_err(GeometryError::Numeric)
                    };
                    let jacobian = map(&a_form, &cap.u)? * map(&b_form, &cap.v)?
                        - map(&a_form, &cap.v)? * map(&b_form, &cap.u)?;
                    volume += determinant.clone().abs() * &cap.height * (area * jacobian).abs();
                }
                return Ok(volume);
            }
            if let Some(loft) = &self.data.certified_lofts[id.index()] {
                return Ok(loft.signed_jacobian().abs() * &loft.parameter_volume);
            }
            if let Some(sweep) = &self.data.certified_curve_sweeps[id.index()] {
                let mut area = sweep
                    .profile
                    .signed_area()
                    .map_err(GeometryError::from)?
                    .ok_or(GeometryError::UnsupportedMeasurement)?
                    .abs();
                for hole in &sweep.holes {
                    area -= hole
                        .signed_area()
                        .map_err(GeometryError::from)?
                        .ok_or(GeometryError::UnsupportedMeasurement)?
                        .abs();
                }
                let path_start = sweep
                    .path
                    .evaluate_real(sweep.path.domain().represented_start()?)?;
                let path_end = sweep
                    .path
                    .evaluate_real(sweep.path.domain().represented_end()?)?;
                let u = Vector3::from(
                    sweep
                        .u_path
                        .evaluate_real(sweep.u_path.domain().represented_start()?)?,
                );
                let v = Vector3::from(
                    sweep
                        .v_path
                        .evaluate_real(sweep.v_path.domain().represented_start()?)?,
                );
                let progress = u.cross(&v).dot(&(path_end - path_start)).abs();
                return Ok(area * progress * &sweep.area_scale_integral);
            }
            if let Some(prism) = &self.data.certified_prisms[id.index()] {
                let area = match &prism.profile {
                    CertifiedPrismProfile::Paths { area, .. }
                    | CertifiedPrismProfile::CurveRegion { area, .. } => {
                        area.clone().ok_or(GeometryError::UnsupportedMeasurement)?
                    }
                };
                let jacobian = prism.u.dot(&prism.v.cross(&prism.extrusion)).abs();
                return Ok(area * jacobian * (&prism.parameter_max - &prism.parameter_min));
            }
            if let Some(axial) = &self.data.certified_axial_shells[id.index()] {
                let mut volume = Real::zero();
                for (band, heights) in axial.bands.iter().zip(axial.heights.windows(2)) {
                    volume += &band.area * (&heights[1] - &heights[0]);
                }
                return Ok(volume * axial.u.dot(&axial.v.cross(&axial.axis)).abs());
            }
            let signed_six_volume = std::iter::once(&solid.outer)
                .chain(solid.voids.iter())
                .map(|shell| self.signed_shell_six_volume(*shell))
                .try_fold(Real::zero(), |sum, volume| {
                    volume.map(|volume| sum + volume)
                })?;
            (signed_six_volume / Real::from(6))
                .map_err(GeometryError::Numeric)
                .map_err(QueryError::from)
        })
    }

    /// Double the native contour integral in traversal order. Fail if the wire
    /// has no supported contour view or its signed area is unavailable.
    pub(in crate::topology) fn signed_wire_double_area(
        &self,
        wire: WireId,
    ) -> Result<Real, GeometryError> {
        self.build_model_wire_contour(wire)?
            .signed_area()
            .map_err(GeometryError::from)?
            .map(|area| Real::from(2) * area)
            .ok_or(GeometryError::UnsupportedMeasurement)
    }

    /// Integrate `u r (R + r cos v) dv` around a torus chart loop of
    /// nonconstant iso segments. Only constant-u edges contribute.
    pub(in crate::topology) fn signed_torus_wire_area(
        &self,
        wire: WireId,
        major_radius: &Real,
        minor_radius: &Real,
    ) -> Result<Real, GeometryError> {
        let wire = self.wire(wire).expect("validated wire ID");
        let mut area = Real::zero();
        for edge_use_id in &wire.edge_uses {
            let edge_use = self.edge_use(*edge_use_id).expect("validated edge-use ID");
            let pcurve = self.pcurve(edge_use.pcurve).expect("validated pcurve ID");
            let line = pcurve
                .line_segment()
                .ok_or(GeometryError::UnsupportedMeasurement)?;
            let u_constant = real_values_equal(line.start().x(), line.end().x())
                .map_err(build_error_geometry)?;
            let v_constant = real_values_equal(line.start().y(), line.end().y())
                .map_err(build_error_geometry)?;
            if u_constant == v_constant {
                return Err(GeometryError::UnsupportedMeasurement);
            }
            if u_constant {
                let delta_v = line.end().y() - line.start().y();
                let delta_sin = line.end().y().clone().sin() - line.start().y().clone().sin();
                area += line.start().x().clone()
                    * minor_radius
                    * (major_radius * delta_v + minor_radius * delta_sin);
            }
        }
        Ok(area)
    }

    /// Accumulate `r² sin(v) du` for an axis-aligned spherical trim.
    /// This sign convention is opposite the positive UV area. The caller
    /// uses its magnitude. Reject slanted or nonlinear pcurves.
    pub(in crate::topology) fn signed_sphere_wire_area(
        &self,
        wire: WireId,
        radius: &Real,
    ) -> Result<Real, GeometryError> {
        let wire = self.wire(wire).expect("validated wire ID");
        let mut area = Real::zero();
        for edge_use_id in &wire.edge_uses {
            let edge_use = self.edge_use(*edge_use_id).expect("validated edge-use ID");
            let line = self
                .pcurve(edge_use.pcurve)
                .expect("validated pcurve ID")
                .line_segment()
                .ok_or(GeometryError::UnsupportedMeasurement)?;
            if real_values_equal(line.start().y(), line.end().y()).map_err(build_error_geometry)? {
                area += radius
                    * radius
                    * line.start().y().clone().sin()
                    * (line.end().x() - line.start().x());
            } else if !real_values_equal(line.start().x(), line.end().x())
                .map_err(build_error_geometry)?
            {
                return Err(GeometryError::UnsupportedMeasurement);
            }
        }
        Ok(area)
    }

    /// Integrate `u v sin(α) dv` along the slant coordinate of each
    /// constant-u side. Require a closed trim of nonconstant iso segments.
    /// Reassemble selected subdivisions before integration so interior
    /// distances cancel without individual scalar projections. Unresolved
    /// restrictions, invalid joins and refused contour storage propagate.
    pub(in crate::topology) fn signed_cone_wire_area(
        &self,
        wire: WireId,
        semi_angle: &Real,
    ) -> Result<Real, GeometryError> {
        let uses = &self.wire(wire).expect("validated wire ID").edge_uses;
        let mut doubled_area = Real::zero();
        let mut integrate = |line: &LineSeg2| -> Result<(), GeometryError> {
            let u_constant = real_values_equal(line.start().x(), line.end().x())
                .map_err(build_error_geometry)?;
            let v_constant = real_values_equal(line.start().y(), line.end().y())
                .map_err(build_error_geometry)?;
            if u_constant == v_constant {
                return Err(GeometryError::UnsupportedMeasurement);
            }
            if u_constant {
                doubled_area += line.start().x().clone()
                    * semi_angle.clone().sin()
                    * (line.end().y() * line.end().y() - line.start().y() * line.start().y());
            }
            Ok(())
        };
        let pcurves = uses.iter().map(|id| {
            let edge_use = self.edge_use(*id).expect("validated edge-use ID");
            self.pcurve(edge_use.pcurve).expect("validated pcurve ID")
        });
        if pcurves
            .clone()
            .any(|p| p.curve().source_restriction().is_some())
        {
            let contour = match self.build_model_wire_contour(wire) {
                Err(GeometryError::UnsupportedPcurveContour) => {
                    return Err(GeometryError::UnsupportedMeasurement);
                }
                result => result?,
            };
            for segment in contour.segments() {
                let Segment2::Line(line) = segment else {
                    return Err(GeometryError::UnsupportedMeasurement);
                };
                integrate(line)?;
            }
        } else {
            for pcurve in pcurves {
                integrate(
                    pcurve
                        .line_segment()
                        .ok_or(GeometryError::UnsupportedMeasurement)?,
                )?;
            }
        }
        (doubled_area / Real::from(2)).map_err(GeometryError::Numeric)
    }

    /// Accumulate six times the oriented volume of an ordinary planar shell.
    /// Use scalar vertex fans for representable polygons and the oriented
    /// plane integral when a selected vertex lacks scalar coordinates.
    /// Cavity winding supplies the sign when the caller combines shells.
    pub(in crate::topology) fn signed_shell_six_volume(
        &self,
        shell: ShellId,
    ) -> Result<Real, GeometryError> {
        let mut sum = Real::zero();
        for face_id in &self.shell(shell).expect("validated shell ID").faces {
            let face = self.face(*face_id).expect("validated face ID");
            for wire_id in face.boundary_wires() {
                let wire = self.wire(*wire_id).expect("validated wire ID");
                let points = wire.edge_uses.iter().map(|edge_use| {
                    let start = self.directed_vertices(*edge_use).0;
                    Ok::<_, GeometryError>(self.vertex(start).expect("validated vertex ID").point())
                });
                sum += match wire_geometry::scalar_fan_six_volume(points)? {
                    Some(volume) => volume,
                    None => wire_geometry::planar_wire_six_volume(
                        self.surface(face.surface).expect("validated surface ID"),
                        &self.build_model_wire_curve_path(*wire_id)?,
                    )?,
                };
            }
        }
        Ok(sum)
    }
}

/// Measure a circular profile perpendicular to the axis on a rectangular
/// trim. At each radius the swept angle is the same, so integrating
/// `r dr` gives half the change in squared radius. Require a one-to-one
/// radius map to exclude collapsed or folded sheets.
///
/// The derivative of squared radius is a sinusoid. Its successive zeros
/// are π apart. On a span of at most π the endpoint signs therefore
/// detect every interior turn, including on a reversed arc. A stationary
/// endpoint is allowed. Reject equal radii to exclude a constant map.
fn flat_circular_revolution_area(
    start: &Vector3,
    end: &Vector3,
    center: &Vector3,
    normal: &Vector3,
    span: &Real,
    sweep: &Real,
) -> Result<Real, QueryError> {
    let slope = |radial: &Vector3| radial.dot(&normal.cross(&(radial - center)));
    if decided_model_order(compare_reals(span, &Real::pi(), crate::STRICT_PREDICATES))?
        == Ordering::Greater
        || decided_model_order(compare_reals(
            &(slope(start) * slope(end)),
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? == Ordering::Less
    {
        return Err(GeometryError::UnsupportedMeasurement.into());
    }
    let difference = end.norm_squared() - start.norm_squared();
    let magnitude = match decided_model_order(compare_reals(
        &difference,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? {
        Ordering::Equal => return Err(GeometryError::UnsupportedMeasurement.into()),
        Ordering::Less => -difference,
        Ordering::Greater => difference,
    };
    Ok((sweep * magnitude / Real::from(2)).map_err(GeometryError::Numeric)?)
}

/// Consume a strict sign before introducing sqrt(area^2), which can obscure
/// cancellation between small analytic patches. Compact only through the
/// native scalar recognizer. An unavailable proof preserves the original
/// exact absolute value; it never selects an orientation by approximation.
fn area_magnitude(signed: Real) -> Real {
    let signed = signed.compact_pi_laurent().unwrap_or(signed);
    match compare_reals(&signed, &Real::zero(), crate::STRICT_PREDICATES) {
        PredicateOutcome::Decided {
            value: std::cmp::Ordering::Less,
            ..
        } => -signed,
        PredicateOutcome::Decided {
            value: std::cmp::Ordering::Equal,
            ..
        } => Real::zero(),
        PredicateOutcome::Decided {
            value: std::cmp::Ordering::Greater,
            ..
        } => signed,
        PredicateOutcome::Unknown { .. } => signed.abs(),
    }
}

impl ArenaModel {
    /// Collect each oriented boundary of a tensor face for Green integration.
    /// Preserve native line, circle and polynomial graph images. Return an
    /// unsupported measurement error if any segment has no such view.
    /// A failed reservation discards both the partial wire and earlier loops.
    fn face_graph_trims(
        &self,
        face: &Face,
    ) -> Result<Vec<Vec<crate::geometry::GraphTrim>>, GeometryError> {
        use crate::geometry::GraphTrim;
        collect_geometry(face.boundary_wires().map(|wire| {
            let uses = &self.wire(*wire).expect("validated wire").edge_uses;
            collect_geometry(uses.iter().map(|use_id| {
                let edge_use = self.edge_use(*use_id).expect("validated edge use");
                let curve = self
                    .pcurve(edge_use.pcurve)
                    .expect("validated pcurve")
                    .curve();
                if let Some((start, end)) = straight_pcurve_segment(curve)? {
                    return Ok(GraphTrim::Line(start, end));
                }
                if let Some(arc) = crate::geometry::circular_arc_of(curve)? {
                    return Ok(GraphTrim::Arc(arc));
                }
                crate::geometry::polynomial_graph_piece(curve)?
                    .map(GraphTrim::Graph)
                    .ok_or(GeometryError::UnsupportedMeasurement)
            }))
        }))
    }
}

/// Recover endpoints of a native line or an unmapped polynomial branch
/// with a linear geometric equation. Try certified coordinates when a
/// scalar view is absent. Return `None` if the straight view is unavailable.
fn straight_pcurve_segment(
    curve: &Curve2,
) -> Result<Option<(CurvePoint2, CurvePoint2)>, GeometryError> {
    if let Some(hypercurve::CurveGeometry2::Line(line)) = curve.geometry() {
        return Ok(Some((
            CurvePoint2::new(line.start().x().clone(), line.start().y().clone()),
            CurvePoint2::new(line.end().x().clone(), line.end().y().clone()),
        )));
    }
    let Some(branch) = curve.polynomial_branch() else {
        return Ok(None);
    };
    if branch.image_transform().is_some() || !branch.rational_maps().is_empty() {
        return Ok(None);
    }
    let equation = branch.topology().geometric_equation();
    for (i, row) in equation.coefficients.iter().enumerate() {
        for (j, coefficient) in row.iter().enumerate() {
            if i + j > 1
                && decided_model_order(compare_reals(
                    coefficient,
                    &Real::zero(),
                    crate::STRICT_PREDICATES,
                ))? != std::cmp::Ordering::Equal
            {
                return Ok(None);
            }
        }
    }
    let scalar = |point: hypercurve::CurvePoint2| -> Result<Option<CurvePoint2>, GeometryError> {
        if let Some(coordinates) = point.coordinates() {
            return Ok(Some(CurvePoint2::new(
                coordinates.x().clone(),
                coordinates.y().clone(),
            )));
        }
        crate::geometry::certified_scalar_point(&point, equation)
    };
    let (Some(start), Some(end)) = (scalar(curve.start())?, scalar(curve.end())?) else {
        return Ok(None);
    };
    Ok(Some((start, end)))
}

/// Integrate one cap boundary or hole in its own chart before applying
/// the cap-to-base determinant. The caller subtracts hole magnitudes.
/// A missing integral or unsupported boundary representation permits
/// exact arc, polynomial or affine circle integration on the admitted
/// cap. Invalid paths and denied work must never authorize a Green sum.
fn tensor_cap_area(path: &CurvePath2) -> crate::GeometryResult<Real> {
    let boundary = path.boundary_loop();
    #[cfg(test)]
    let boundary = crate::error::refusals::Query::CapBoundary.inject(boundary);
    match boundary {
        Ok(contour) => {
            let area = crate::error::classified(contour.signed_area())?;
            if let Some(area) = resolve_planar_classification(area)? {
                return Ok(area.abs());
            }
        }
        Err(hypercurve::ExactCurveError::Blocked(blocker))
            if blocker.reason() == hypercurve::UncertaintyReason::Unsupported => {}
        Err(error) => return Err(GeometryError::from(error)),
    }
    let contour_area = |segments| -> Result<Option<Real>, GeometryError> {
        Ok(Contour2::try_new(segments)?
            .signed_area()?
            .map(|area| area.abs()))
    };
    // Circle-branch boundaries measure through their exact
    // native arc views; the boundary curves stay authoritative.
    let mut segments = reserved_geometry_buffer(path.curves().len())?;
    for curve in path.curves() {
        match curve.geometry() {
            Some(CurveGeometry2::Line(line)) => {
                segments.push(Segment2::Line(line.clone()));
            }
            _ => match crate::geometry::circular_arc_of(curve)? {
                Some(arc) => segments.push(Segment2::Arc(arc)),
                None => break,
            },
        }
    }
    if segments.len() == path.curves().len()
        && let Some(area) = contour_area(segments)?
    {
        return Ok(area);
    }
    // Lines and polynomial-graph pieces: an exact Green sum
    // of x dy, the graph pieces in their source parameter.
    let mut doubled = Some(Real::zero());
    let x_form = hypersolve::BivariatePolynomial::new(geometry_vec([
        geometry_vec([Real::zero()])?,
        geometry_vec([Real::one()])?,
    ])?);
    for curve in path.curves() {
        let Some(sum) = doubled.as_mut() else {
            break;
        };
        match curve.geometry() {
            Some(CurveGeometry2::Line(line)) => {
                let (start, end) = (line.start(), line.end());
                *sum = sum.clone() + (start.x() + end.x()) * (end.y() - start.y());
            }
            _ => match crate::geometry::polynomial_graph_piece(curve)? {
                Some(piece) => {
                    *sum = sum.clone()
                        + piece.integral(&x_form, hypercurve::Axis2::Y)? * Real::from(2);
                }
                None => doubled = None,
            },
        }
    }
    if let Some(doubled) = doubled {
        return Ok((doubled / Real::from(2))
            .map_err(GeometryError::Numeric)?
            .abs());
    }
    // Otherwise every curved piece may be an affine image of a
    // circle arc in one shared source chart: measure there, with
    // lines pulled back, and scale by |det| of that view.
    let mut view: Option<[Real; 6]> = None;
    let mut arcs = reserved_geometry_buffer(path.curves().len())?;
    for curve in path.curves() {
        if matches!(curve.geometry(), Some(CurveGeometry2::Line(_))) {
            arcs.push(None);
            continue;
        }
        let (arc, piece_view) = crate::geometry::source_circular_arc(curve)?
            .ok_or(GeometryError::UnsupportedMeasurement)?;
        match &view {
            None => view = Some(piece_view),
            Some(view) => {
                for (a, b) in view.iter().zip(&piece_view) {
                    if decided_model_order(compare_reals(a, b, crate::STRICT_PREDICATES))?
                        != std::cmp::Ordering::Equal
                    {
                        return Err(GeometryError::UnsupportedMeasurement);
                    }
                }
            }
        }
        arcs.push(Some(arc));
    }
    let [a, b, d, e, x, y] = view.ok_or(GeometryError::UnsupportedMeasurement)?;
    let determinant = &a * &e - &b * &d;
    let inverse = |value: Real| (value / &determinant).map_err(GeometryError::Numeric);
    let (ia, ib, id, ie) = (
        inverse(e.clone())?,
        inverse(-b.clone())?,
        inverse(-d.clone())?,
        inverse(a.clone())?,
    );
    let pull = |point: &hypercurve::Point2| {
        let (px, py) = (point.x() - &x, point.y() - &y);
        hypercurve::Point2::new(&ia * &px + &ib * &py, &id * &px + &ie * &py)
    };
    let mut segments = reserved_geometry_buffer(arcs.len())?;
    for (curve, arc) in path.curves().iter().zip(arcs) {
        segments.push(match (arc, curve.geometry()) {
            (Some(arc), _) => Segment2::Arc(arc),
            (None, Some(CurveGeometry2::Line(line))) => {
                Segment2::Line(LineSeg2::try_new(pull(line.start()), pull(line.end()))?)
            }
            _ => return Err(GeometryError::UnsupportedMeasurement),
        });
    }
    let area = contour_area(segments)?.ok_or(GeometryError::UnsupportedMeasurement)?;
    Ok(area * determinant.abs())
}

#[cfg(test)]
/// Exercise cap fallback decisions separately from the outer work receipt.
mod tests {
    use super::*;
    use crate::error::refusals::{Query, check};
    use crate::reservation::with_refused_reservation;

    /// The triangle has area one. Its vertical edge alone has
    /// nonzero integral of x dy, but cannot bound a region.
    fn cap(closed: bool) -> CurvePath2 {
        let [a, b, c] = [(0, 0), (1, 0), (1, 2)].map(|(x, y)| CurvePoint2::from_values(x, y));
        let line = |p, q| Curve2::try_from(LineSeg2::try_new(p, q).unwrap()).unwrap();
        let mut curves = vec![line(a.clone(), b.clone()), line(b, c.clone())];
        if closed {
            curves.push(line(c, a));
        }
        CurvePath2::try_new(curves).unwrap()
    }

    /// An invalid seam cannot fall through to the polynomial Green sum.
    #[test]
    fn tensor_cap_requires_a_closed_boundary() {
        let path = cap(false);
        let error = path.boundary_loop().unwrap_err();
        assert!(matches!(
            error,
            hypercurve::ExactCurveError::Invalid {
                cause: hypercurve::CurveError::OpenCurvePath,
                ..
            }
        ));
        assert_eq!(tensor_cap_area(&path), Err(GeometryError::from(error)));
    }

    /// Unsupported promotion can use native lines. Storage and solver
    /// refusals retain the original operation and family instead.
    #[test]
    fn tensor_cap_retries_only_a_missing_representation() {
        let path = cap(true);
        check(Query::CapBoundary, || tensor_cap_area(&path), |error| error);
        assert_eq!(tensor_cap_area(&path), Ok(Real::one()));
    }

    /// A cancelled cold query must stop inside the cap calculation
    /// even before the enclosing work scope rejects publication.
    #[test]
    fn tensor_cap_cancellation_and_retry() {
        use hypersolve::work_budget::{CancellationToken, with_cancellable_budget};
        let path = cap(true);
        let token = CancellationToken::new();
        let mut observed = None;
        let stopped = with_cancellable_budget(crate::WorkBudget::UNLIMITED, &token, || {
            token.cancel();
            observed = Some(tensor_cap_area(&path));
        });
        assert_eq!(
            stopped.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
        assert!(
            matches!(observed, Some(Err(GeometryError::PlanarCurve(
            hypercurve::ExactCurveError::Blocked(blocker)
        ))) if blocker.reason()==hypercurve::UncertaintyReason::BudgetExhausted),
            "{observed:?}"
        );
        assert_eq!(tensor_cap_area(&path), Ok(Real::one()));
    }

    /// Stretch the positive quarter circle by two in x. The source chart
    /// has area pi/4, so both traversals of the cap must give pi/2.
    /// A refused source or segment buffer cannot yield a prefix area.
    #[test]
    fn tensor_cap_affine_circle_retry() {
        use hypersolve::BivariatePolynomial as Polynomial;
        use hypersolve::bivariate_topology::{BivariateCurveDomain, decompose_bivariate_curve};

        let equation = Polynomial::new(vec![
            vec![(-1).into(), 0.into(), 1.into()],
            vec![],
            vec![1.into()],
        ]);
        let domain = BivariateCurveDomain {
            first: [0.into(), 1.into()],
            second: [0.into(), 1.into()],
        };
        let topology = decompose_bivariate_curve(&equation, &domain, Default::default()).unwrap();
        let set =
            hypercurve::PolynomialCurveSet2::from_topology(topology, Default::default()).unwrap();
        let [quarter] = set.curves() else {
            panic!("expected a single quadrant")
        };
        let stretch = hypercurve::RationalMap2::new(
            [
                Polynomial::new(vec![vec![], vec![2.into()]]),
                Polynomial::new(vec![vec![0.into(), 1.into()]]),
            ],
            Polynomial::new(vec![vec![1.into()]]),
        );
        let ellipse = quarter.rational_image(&stretch).unwrap();
        let origin = CurvePoint2::from_values(0, 0);
        let mut axes = [
            CurvePoint2::from_values(2, 0),
            CurvePoint2::from_values(0, 1),
        ];
        if ellipse
            .start()
            .coincides_with(&axes[0].clone().into())
            .unwrap()
        {
            axes.swap(0, 1);
        }
        let [end, start] = axes;
        let path = CurvePath2::try_new(vec![
            ellipse,
            LineSeg2::try_new(end, origin.clone())
                .unwrap()
                .try_into()
                .unwrap(),
            LineSeg2::try_new(origin, start)
                .unwrap()
                .try_into()
                .unwrap(),
        ])
        .unwrap();
        let expected = (Real::pi() / Real::from(2)).unwrap();
        for path in [&path, &path.reversed().unwrap()] {
            let area = || tensor_cap_area(path);
            let refused = Err(GeometryError::Numeric(hyperreal::Problem::Exhausted));
            assert_eq!(with_refused_reservation::<Segment2, _>(0, area), refused);
            assert_eq!(
                with_refused_reservation::<Option<CircularArc2>, _>(0, area),
                refused
            );
            assert_eq!(with_refused_reservation::<Segment2, _>(1, area), refused);
            assert_eq!(area(), Ok(expected.clone()));
        }
    }

    /// The nonuniform quadratic x chart covers a unit square exactly.
    /// Refusing its trim row or the containing loop table leaves the
    /// public face available for the same area query.
    #[test]
    fn tensor_graph_trims_retry() {
        use crate::geometry::GraphTrim;
        let controls = [0, 1]
            .map(|y| {
                [
                    Real::zero(),
                    (Real::one() / Real::from(4)).unwrap(),
                    Real::one(),
                ]
                .map(|x| Point3::new(x, y.into(), Real::zero()))
                .to_vec()
            })
            .to_vec();
        let sheet =
            crate::builder::rational_bezier_patch(controls, vec![vec![Real::one(); 3]; 2]).unwrap();
        let face = sheet.model().faces().next().unwrap();
        let area = || face.area();
        let refused = Err(QueryError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted,
        )));
        assert_eq!(area(), Ok(Real::one()));
        assert_eq!(with_refused_reservation::<GraphTrim, _>(0, area), refused);
        assert_eq!(
            with_refused_reservation::<Vec<GraphTrim>, _>(0, area),
            refused
        );
        assert_eq!(area(), Ok(Real::one()));
    }
}
