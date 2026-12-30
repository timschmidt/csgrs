//! Replay the product of a simple positive-radius profile and a full turn.
//!
//! Every source chart is checked from ordinary face/edge records. Neither
//! constructor identity nor an optional area/volume integral is evidence.

use super::revolution::RevolutionFaces;
use crate::reservation::{
    collect_geometry, push_geometry, reserve_geometry_slot, reserved_geometry_buffer,
};
use crate::topology::*;
use std::cmp::Ordering;

/// Insert one exact angular or meridian grid coordinate in increasing
/// order. Equal values share the existing cut even across representations.
/// An undecided comparison or refused growth leaves the grid unchanged.
/// Equal cuts need no reservation, even in a full buffer.
fn insert_parameter(values: &mut Vec<Parameter>, value: &Parameter) -> Result<(), BuildError> {
    for (index, existing) in values.iter().enumerate() {
        match value.compare(existing)? {
            Ordering::Equal => return Ok(()),
            Ordering::Less => {
                reserve_geometry_slot(values)?;
                values.insert(index, value.clone());
                return Ok(());
            }
            Ordering::Greater => {}
        }
    }
    push_geometry(values, value.clone())?;
    Ok(())
}

/// Recover a previously inserted coordinate by exact value. A missing
/// cut invalidates the domain instead of extending the grid during replay.
fn parameter_index(values: &[Parameter], value: &Parameter) -> Result<usize, BuildError> {
    for (index, existing) in values.iter().enumerate() {
        if value.compare(existing)? == Ordering::Equal {
            return Ok(index);
        }
    }
    // Every query below uses a value inserted into this same exact grid.
    Err(GeometryError::InvalidParameterDomain.into())
}

impl ArenaModelBuilder {
    /// A simple axis-aligned line boundary lies on all four sides of its
    /// envelope. Extra collinear vertices are allowed, but an interior detour
    /// cannot stand in for a rectangle. Wire simplicity/closure and orientation
    /// have already been checked by face admission.
    fn retained_revolution_rectangle(
        &self,
        face: FaceId,
    ) -> Result<Option<[Parameter; 4]>, BuildError> {
        let face = self.face_ref(face)?;
        let Some(outer) = face.outer() else {
            return Ok(None);
        };
        let wire = self.wire_ref(outer)?;
        let mut endpoints = reserved_geometry_buffer(wire.edge_uses.len())?;
        let mut u_values = Vec::new();
        let mut v_values = Vec::new();
        for usage in &wire.edge_uses {
            let curve = self.pcurve_ref(self.edge_use_ref(*usage)?.pcurve)?.curve();
            if curve.family() != CurveFamily2::Line {
                return Ok(None);
            }
            let coordinate = |point: hypercurve::CurvePoint2, x: bool| {
                point
                    .affine_form(
                        Real::from(i32::from(x)),
                        Real::from(i32::from(!x)),
                        Real::zero(),
                    )
                    .parameter()
                    .map(Parameter::from)
                    .map_err(GeometryError::from)
            };
            let u0 = coordinate(curve.start(), true)?;
            let u1 = coordinate(curve.end(), true)?;
            let v0 = coordinate(curve.start(), false)?;
            let v1 = coordinate(curve.end(), false)?;
            let u_constant = u0.compare(&u1)? == Ordering::Equal;
            let v_constant = v0.compare(&v1)? == Ordering::Equal;
            if u_constant == v_constant {
                return Ok(None);
            }
            insert_parameter(&mut u_values, &u0)?;
            insert_parameter(&mut u_values, &u1)?;
            insert_parameter(&mut v_values, &v0)?;
            insert_parameter(&mut v_values, &v1)?;
            endpoints.push((u0, v0, u_constant));
        }
        if u_values.len() < 2 || v_values.len() < 2 {
            return Ok(None);
        }
        let bounds = [
            u_values[0].clone(),
            u_values.last().unwrap().clone(),
            v_values[0].clone(),
            v_values.last().unwrap().clone(),
        ];
        for (u, v, u_constant) in endpoints {
            let (value, lower, upper) = if u_constant {
                (&u, &bounds[0], &bounds[1])
            } else {
                (&v, &bounds[2], &bounds[3])
            };
            if value.compare(lower)? != Ordering::Equal && value.compare(upper)? != Ordering::Equal
            {
                return Ok(None);
            }
        }
        Ok(Some(bounds))
    }

    /// Recognize complete planar-image meridians sharing one oriented axis
    /// and angular origin. Each surface needs a single cover of its whole
    /// parameter domain over one turn. Reconstruct the loop in increasing
    /// spatial parameter order, accounting for reversed source charts.
    /// Require a simple counterclockwise profile at positive radius.
    /// An incompatible layout returns `None`. Comparison, projection, cover
    /// and curve errors propagate. Cavity ownership is checked separately.
    /// The caller has checked shell orientation, trim boundaries, surface
    /// kind and minimum face counts. Reuse its ordered groups. Refused
    /// coordinate, rectangle and path buffers fail the entire proof.
    pub(super) fn certified_retained_revolution_shell(
        &self,
        sides: &RevolutionFaces<'_>,
    ) -> Result<Option<CertifiedRevolutionShell>, BuildError> {
        let mut common_origin = None;
        let mut common_axis = None;
        let mut common_ray: Option<Vector3> = None;
        let mut angular_origin: Option<Real> = None;
        let mut profiles = reserved_geometry_buffer(sides.groups().count())?;
        for (surface, faces) in sides.groups() {
            let SurfaceExactData::Revolution {
                profile,
                axis_origin,
                axis,
            } = self.surface_ref(surface)?.exact_data()
            else {
                return Ok(None);
            };
            let Curve3ExactData::PlanarImage(image) = *profile else {
                return Ok(None);
            };
            if let Some(expected) = &common_origin
                && !points_equal(expected, &axis_origin)?
            {
                return Ok(None);
            }
            if let Some(expected) = &common_axis
                && !vectors_equal(expected, &axis)?
            {
                return Ok(None);
            }
            common_origin.get_or_insert_with(|| axis_origin.clone());
            common_axis.get_or_insert_with(|| axis.clone());
            let spatial = Curve3::from_planar_image(*image.clone())?;
            if common_ray.is_none() {
                let mut radial = &image.u - axis.clone() * axis.dot(&image.u);
                if real_values_equal(&radial.norm_squared(), &Real::zero())? {
                    radial = &image.v - axis.clone() * axis.dot(&image.v);
                }
                let length = radial
                    .norm_squared()
                    .sqrt()
                    .map_err(GeometryError::Numeric)?;
                if real_values_equal(&length, &Real::zero())? {
                    return Ok(None);
                }
                let mut ray = (radial / length).map_err(GeometryError::Numeric)?;
                let start = spatial.point_at(spatial.domain().start())?;
                match start
                    .compare_linear_form(&ray, &ray.dot(&(&axis_origin - Point3::origin())))?
                {
                    Ordering::Less => ray = -ray,
                    Ordering::Equal => return Ok(None),
                    Ordering::Greater => {}
                }
                common_ray = Some(ray);
            }
            let ray = common_ray
                .as_ref()
                .expect("nonzero radial frame establishes ray");
            let normal = ray.cross(&axis);
            for direction in [
                &image.origin - &axis_origin,
                image.u.clone(),
                image.v.clone(),
            ] {
                if !real_values_equal(&normal.dot(&direction), &Real::zero())? {
                    return Ok(None);
                }
            }
            let mut u_values = Vec::new();
            let mut v_values = Vec::new();
            let mut rectangles = reserved_geometry_buffer(faces.len())?;
            for face in faces {
                let Some(rectangle) = self.retained_revolution_rectangle(face)? else {
                    return Ok(None);
                };
                for u in &rectangle[..2] {
                    insert_parameter(&mut u_values, u)?;
                }
                for v in &rectangle[2..] {
                    insert_parameter(&mut v_values, v)?;
                }
                rectangles.push(rectangle);
            }
            if u_values.len() < 2 || v_values.len() < 2 {
                return Ok(None);
            }
            let (Some(u_min), Some(u_max)) =
                (u_values[0].try_real(), u_values.last().unwrap().try_real())
            else {
                return Ok(None);
            };
            if !real_values_equal(&(u_max - u_min), &Real::tau())?
                || v_values[0].compare(spatial.domain().start())? != Ordering::Equal
                || v_values.last().unwrap().compare(spatial.domain().end())? != Ordering::Equal
            {
                return Ok(None);
            }
            if let Some(expected) = &angular_origin
                && !real_values_equal(expected, u_min)?
            {
                return Ok(None);
            }
            angular_origin.get_or_insert_with(|| u_min.clone());
            let rectangles = collect_geometry(rectangles.iter().map(
                |[u0, u1, v0, v1]| -> Result<_, BuildError> {
                    Ok([
                        parameter_index(&u_values, u0)?,
                        parameter_index(&u_values, u1)?,
                        parameter_index(&v_values, v0)?,
                        parameter_index(&v_values, v1)?,
                    ])
                },
            ))?;
            if !super::rectangular_cover::exactly_covers(
                u_values.len() - 1,
                v_values.len() - 1,
                &rectangles,
            )? {
                return Ok(None);
            }
            let projected = image.materialize_plane_projection(&axis_origin, ray, &axis)?;
            let curve = projected.curve();
            // The source traversal is not an orientation certificate for an
            // independently authored spatial parameter map. Follow increasing
            // spatial v, even if a cold archive stores the source backwards.
            let source_increases = curve
                .parameter_endpoints()
                .0
                .compare(curve.parameter_endpoints().1)
                .map_err(GeometryError::from)?
                == Ordering::Less;
            let map_increases = decided_model_order(compare_reals(
                &image.source_scale,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Greater;
            profiles.push(if source_increases == map_increases {
                curve.clone()
            } else {
                curve.reversed().map_err(GeometryError::from)?
            });
        }
        if profiles.is_empty() {
            return Ok(None);
        }
        let mut ordered = reserved_geometry_buffer(profiles.len())?;
        ordered.push(profiles.remove(0));
        while !profiles.is_empty() {
            let end = ordered.last().unwrap().end();
            let mut next = None;
            for (i, curve) in profiles.iter().enumerate() {
                if end
                    .coincides_with(&curve.start())
                    .map_err(GeometryError::from)?
                    && next.replace(i).is_some()
                {
                    return Ok(None);
                }
            }
            let Some(index) = next else { return Ok(None) };
            ordered.push(profiles.remove(index));
        }
        if !ordered
            .last()
            .unwrap()
            .end()
            .coincides_with(&ordered[0].start())
            .map_err(GeometryError::from)?
        {
            return Ok(None);
        }
        let path = CurvePath2::try_new(ordered).map_err(GeometryError::from)?;
        if path
            .simple_loop_orientation()
            .map_err(GeometryError::from)?
            != hypercurve::CurveLoopOrientation2::Counterclockwise
        {
            return Ok(None);
        }
        for curve in path.curves() {
            if !positive_radius(curve)? {
                return Ok(None);
            }
        }
        Ok(Some(CertifiedRevolutionShell {
            axis_origin: common_origin.expect("nonempty revolution groups"),
            axis: common_axis.expect("nonempty revolution groups"),
            profile: CertifiedRevolutionBoundary::Curved(path),
            voids: Vec::new(),
        }))
    }
}

#[cfg(test)]
/// Replay controls for the retained shell's angular and meridian grid.
mod tests {
    use super::*;

    /// Revolve a rectangle whose bottom side is an exact normal parallel.
    /// Its stored planar image requires the retained grid proof.
    fn retained_shell() -> (ArenaModelBuilder, ShellId) {
        let p = |x, y| CurvePoint2::from_values(x, y);
        let parallel = QuadraticBezier2::new(p(2, 0), p(3, 0), p(4, 0))
            .parallel_left(Real::one())
            .unwrap();
        let bottom = Curve2::try_analytic_parallel(
            parallel,
            hypercurve::BezierParameterRange2::try_new(
                hypercurve::BezierParameter2::Exact(Real::zero()),
                hypercurve::BezierParameter2::Exact(Real::one()),
            )
            .unwrap(),
        )
        .unwrap();
        let path = CurvePath2::try_new(vec![
            bottom,
            Curve2::try_from(LineSeg2::try_new(p(4, 1), p(4, 2)).unwrap()).unwrap(),
            Curve2::try_from(LineSeg2::try_new(p(4, 2), p(2, 2)).unwrap()).unwrap(),
            Curve2::try_from(LineSeg2::try_new(p(2, 2), p(2, 1)).unwrap()).unwrap(),
        ])
        .unwrap();
        let (model, _) = crate::construction::revolve_path(&path).unwrap();
        let mut builder = ArenaModelBuilder::new();
        let solids = model.append_to_builder(&mut builder).unwrap();
        let shell = builder.solids[solids[0].index()].outer;
        (builder, shell)
    }

    /// Cover insertion before and after a full parameter array. An equal
    /// cut needs no space. A refused new cut leaves the old order intact.
    #[test]
    fn revolution_storage_parameter_growth() {
        use crate::reservation::with_refused_reservation;
        for x in [-1, 1] {
            let zero = Parameter::from(Real::zero());
            let cut = Parameter::from(Real::from(x));
            let mut values = vec![zero.clone()];
            let result = with_refused_reservation::<Parameter, _>(0, || {
                insert_parameter(&mut values, &zero)?;
                insert_parameter(&mut values, &cut)
            });
            assert_eq!(
                result,
                Err(BuildError::Geometry(GeometryError::Numeric(
                    hyperreal::Problem::Exhausted,
                )))
            );
            assert_eq!(values.len(), 1);
            assert_eq!(values[0].compare(&zero).unwrap(), Ordering::Equal);
            insert_parameter(&mut values, &cut).unwrap();
            assert_eq!(values.len(), 2);
            assert_eq!(values[0].compare(&values[1]).unwrap(), Ordering::Less);
            assert_eq!(parameter_index(&values, &cut).unwrap(), usize::from(x > 0));
        }
    }

    /// Exhaust the retained face, grid and profile tables independently.
    /// Retrying the same builder must recover all four spans in order.
    #[test]
    fn revolution_storage_retained_tables() {
        use crate::reservation::with_refused_layout;
        let (builder, shell) = retained_shell();
        let prove = || builder.certified_revolution_shell(shell);
        let expected = prove().unwrap().unwrap().profile.as_curve_path().unwrap();
        #[cfg(feature = "dispatch-trace")]
        super::super::revolution::check_revolution_dispatch(prove, 509, 424);
        let denied = || prove().err();
        let exhausted = Some(BuildError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted,
        )));
        assert_eq!(
            with_refused_layout::<(Parameter, Parameter, bool), _>(Some(4), 0, denied),
            exhausted
        );
        assert_eq!(
            with_refused_layout::<[Parameter; 4], _>(Some(4), 0, denied),
            exhausted
        );
        assert_eq!(
            with_refused_layout::<[usize; 4], _>(Some(4), 0, denied),
            exhausted
        );
        for skip in 0..2 {
            assert_eq!(
                with_refused_layout::<Curve2, _>(Some(4), skip, denied),
                exhausted
            );
        }
        let retry = prove().unwrap().unwrap().profile.as_curve_path().unwrap();
        assert_eq!(retry.curves().len(), 4);
        assert_eq!(retry.curves(), expected.curves());
    }

    #[test]
    /// Duplicate one quarter in an otherwise valid sixteen-face shell.
    /// An unchanged face count must not hide the missing quarter.
    fn retained_shell_cover_rejects_a_gap_hidden_by_a_duplicate_face() {
        let (mut builder, shell) = retained_shell();
        assert!(
            builder
                .certified_oriented_revolution_shell(shell, Orientation::Forward)
                .unwrap()
                .is_some()
        );
        // Retain the number of faces and each face's already-admitted image.
        // Counting faces or total interval extent alone would miss this hole.
        let faces = &mut builder.shells[shell.index()].faces;
        assert_eq!(faces.len(), 16);
        faces[1] = faces[0];
        assert!(
            builder
                .certified_oriented_revolution_shell(shell, Orientation::Forward)
                .unwrap()
                .is_none()
        );
    }
}
