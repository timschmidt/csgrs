//! Joint UV evaluation without reconstructing independent selected coordinates.

use super::*;

mod rational;
/// Share the joint rational evaluator and native homogeneous coefficient maps with section construction.
pub(super) use rational::{RationalSurfacePoint, nurbs_span_coefficients, tensor_coefficients};

/// Project only the unwrapped longitude for the native sine and cosine
/// laws. A cylinder height or cone slant distance can stay selected.
pub(super) fn ruling_angle(uv: &hypercurve::CurvePoint2) -> GeometryResult<Real> {
    let angle = uv
        .affine_form(Real::one(), Real::zero(), Real::zero())
        .parameter()?;
    angle
        .scalar()
        .cloned()
        .ok_or(GeometryError::UnsupportedSelectedEvaluation)
}

impl Surface {
    /// For a cone S(u,v) = apex + v D(u), evaluate D′ and D at the
    /// selected longitude without dividing by v. Both are represented
    /// vectors at unit distance. An unavailable angle blocks the chart.
    fn cone_unit_partials(&self, uv: &hypercurve::CurvePoint2) -> GeometryResult<SurfacePartials> {
        self.represented_partials(&Point2::new(ruling_angle(uv)?, Real::one()))
    }

    /// Evaluates a joint UV point, retaining its exact source when necessary.
    ///
    /// Stored UV coordinates use the native surface evaluator. A selected point
    /// on a plane retains the plane and the entire UV point, including any shared
    /// root or fiber selector. Its spatial coordinates need not be available as
    /// independent scalars. Coordinate and linear-form queries reuse that source.
    ///
    /// Rational Bézier and NURBS tensors, and extrusions of native rational
    /// profiles, retain joint rational images with checked denominators. NURBS
    /// queries retain the original knot chart, including internal knot ownership.
    /// At a scalar longitude a cylinder accepts a selected height and a cone
    /// accepts a selected nonnegative slant distance from the apex. The
    /// affine image along the ruling retains the joint UV and surface.
    /// Closed and lower-bounded domains are checked before evaluation.
    /// Periodic axes accept any real parameter. An unavailable angle
    /// or other unsupported field can still block evaluation.
    ///
    /// A refused local control grid, evaluation buffer, coefficient copy
    /// or shared image returns numeric exhaustion. For a selected rational image
    /// the original weight must pass its nonzero check before the point
    /// is retained. Refused NURBS basis storage retains the solver's
    /// span-substitution status. A failed profile sum or tensor product
    /// returns numeric exhaustion. Scalar arithmetic can still allocate.
    ///
    /// ```
    /// use hyperbrep::{Surface, Point3, Vector3};
    /// let plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y())?;
    /// let uv = hypercurve::Point2::from_values(2, 3).into();
    /// let point = plane.point_at(&uv)?;
    /// assert_eq!(point.try_coordinates(), Some(&Point3::new(2.into(), 3.into(), 0.into())));
    /// # Ok::<(), hyperbrep::GeometryError>(())
    /// ```
    pub fn point_at(&self, parameter: &hypercurve::CurvePoint2) -> GeometryResult<GeometricPoint3> {
        crate::context::strict(|| {
            if let Some(point) = parameter.coordinates() {
                return self
                    .evaluate_real(&Point2::new(point.x().clone(), point.y().clone()))
                    .map(GeometricPoint3::from_coordinates);
            }
            self.validate_selected_uv(parameter)?;
            GeometricPoint3::from_surface_image(self, parameter)
        })
    }

    /// Exact first partials in the authored UV chart, retaining joint selected
    /// values. Planes, rational tensors and admitted profile extrusions accept
    /// selected parameters. An extrusion evaluates its profile derivative at u
    /// and returns the extrusion direction for the v partial. Every represented
    /// analytic family remains supported. At a nonsmooth NURBS knot the result
    /// is the derivative of the span to the right, except at the final closed
    /// endpoint where the last span supplies the left derivative. Selected
    /// cylinder heights and cone slant distances require a scalar longitude.
    /// On the cone the angular partial scales with the distance and vanishes
    /// at the apex. The distance partial remains the unit ruling direction.
    ///
    /// For a selected tensor with homogeneous numerator X and weight W,
    /// each component uses `(X′W − XW′) / W²` at that same UV selection.
    /// Refusal of a local grid, derivative buffer, quotient-rule product
    /// or difference, denominator copy or vector definition returns numeric
    /// exhaustion before either partial is published. A NURBS basis
    /// failure preserves its knot-span status, including unavailable storage.
    pub fn partials_at(
        &self,
        parameter: &hypercurve::CurvePoint2,
    ) -> GeometryResult<SurfacePartials> {
        crate::context::strict(|| {
            if let Some(point) = parameter.coordinates() {
                return self
                    .represented_partials(&Point2::new(point.x().clone(), point.y().clone()));
            }
            self.validate_selected_uv(parameter)?;
            match &self.data.geometry {
                SurfaceGeometry::Plane(plane) => Ok(SurfacePartials::from_coordinates(
                    plane.u.clone(),
                    plane.v.clone(),
                )),
                // Neither partial depends on height. Differentiating the
                // point's fixed-angle restriction would lose the u partial.
                SurfaceGeometry::Cylinder(_) => {
                    self.represented_partials(&Point2::new(ruling_angle(parameter)?, Real::zero()))
                }
                SurfaceGeometry::Cone(_) => {
                    let SurfacePartials { u, v } = self.cone_unit_partials(parameter)?;
                    Ok(SurfacePartials {
                        u: GeometricVector3::from_uv_basis(
                            parameter,
                            &Vector3::zeros(),
                            u.require_coordinates()?,
                        )?,
                        v,
                    })
                }
                SurfaceGeometry::Extrusion(surface) => {
                    let u = Parameter::from(
                        parameter
                            .affine_form(Real::one(), Real::zero(), Real::zero())
                            .parameter()?,
                    );
                    Ok(SurfacePartials {
                        u: surface.profile.derivative_at(&u, 1)?,
                        v: GeometricVector3::from_coordinates(surface.direction.clone()),
                    })
                }
                SurfaceGeometry::RationalBezier(_) | SurfaceGeometry::Nurbs(_) => {
                    RationalSurfacePoint::new(self, parameter)?.partials(parameter)
                }
                _ => Err(GeometryError::UnsupportedSelectedEvaluation),
            }
        })
    }

    /// Test each constrained axis through an affine form of the same UV selection.
    /// Closed ranges include their endpoints and lower bounds include equality.
    /// A proved exclusion is a domain error. An undecided comparison propagates.
    pub(super) fn validate_selected_uv(
        &self,
        parameter: &hypercurve::CurvePoint2,
    ) -> GeometryResult<()> {
        for (domain, axis) in [(&self.data.domain.u, 0), (&self.data.domain.v, 1)] {
            if matches!(
                domain,
                SurfaceParameterDomain::Unbounded | SurfaceParameterDomain::Periodic { .. }
            ) {
                continue;
            }
            let form = parameter.affine_form(Real::from(1 - axis), Real::from(axis), Real::zero());
            let contained = match domain {
                SurfaceParameterDomain::Closed(range) => {
                    range.contains(&Parameter::from(form.parameter()?))?
                }
                SurfaceParameterDomain::LowerBounded { start } => {
                    form.compare_to_real(start)? != Ordering::Less
                }
                SurfaceParameterDomain::Unbounded | SurfaceParameterDomain::Periodic { .. } => true,
            };
            if !contained {
                return Err(GeometryError::SurfaceParameterOutsideDomain);
            }
        }
        Ok(())
    }
}

#[cfg(test)]
/// Exact spatial expectations for directly represented UV coordinates.
mod tests {
    use super::*;

    #[test]
    /// Evaluate one authored coordinate pair on each analytic, swept and rational tensor family.
    fn represented_uvs_preserve_every_surface_family() {
        let half = (Real::one() / Real::from(2)).unwrap();
        let profile = Curve3::line(
            Point3::new(1.into(), 0.into(), 0.into()),
            Point3::new(2.into(), 0.into(), 0.into()),
        )
        .unwrap();
        let controls = vec![
            vec![Point3::origin(), Point3::new(0.into(), 1.into(), 0.into())],
            vec![
                Point3::new(1.into(), 0.into(), 0.into()),
                Point3::new(1.into(), 1.into(), 1.into()),
            ],
        ];
        let cases = [
            (
                Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap(),
                (2.into(), 3.into()),
                Point3::new(2.into(), 3.into(), 0.into()),
            ),
            (
                Surface::cylinder(
                    Point3::origin(),
                    Vector3::x(),
                    Vector3::y(),
                    Vector3::z(),
                    3.into(),
                )
                .unwrap(),
                (0.into(), 2.into()),
                Point3::new(3.into(), 0.into(), 2.into()),
            ),
            (
                Surface::sphere(
                    Point3::origin(),
                    Vector3::x(),
                    Vector3::y(),
                    Vector3::z(),
                    3.into(),
                )
                .unwrap(),
                (0.into(), 0.into()),
                Point3::new(3.into(), 0.into(), 0.into()),
            ),
            (
                Surface::cone(
                    Point3::origin(),
                    Vector3::x(),
                    Vector3::y(),
                    Vector3::z(),
                    (Real::pi() / Real::from(4)).unwrap(),
                )
                .unwrap(),
                (0.into(), 0.into()),
                Point3::origin(),
            ),
            (
                Surface::torus(
                    Point3::origin(),
                    Vector3::x(),
                    Vector3::y(),
                    Vector3::z(),
                    3.into(),
                    1.into(),
                )
                .unwrap(),
                (0.into(), 0.into()),
                Point3::new(4.into(), 0.into(), 0.into()),
            ),
            (
                Surface::extrusion(profile.clone(), Vector3::z()).unwrap(),
                (half.clone(), 3.into()),
                Point3::new(Real::one() + &half, 0.into(), 3.into()),
            ),
            (
                Surface::revolution(profile, Point3::origin(), Vector3::z()).unwrap(),
                ((Real::pi() / Real::from(2)).unwrap(), half.clone()),
                Point3::new(0.into(), Real::one() + &half, 0.into()),
            ),
            (
                Surface::rational_bezier(controls.clone(), vec![vec![1.into(); 2]; 2]).unwrap(),
                (half.clone(), half.clone()),
                Point3::new(half.clone(), half.clone(), &half * &half),
            ),
            (
                Surface::nurbs(
                    1,
                    1,
                    controls,
                    vec![vec![1.into(); 2]; 2],
                    vec![0.into(), 0.into(), 1.into(), 1.into()],
                    vec![0.into(), 0.into(), 1.into(), 1.into()],
                )
                .unwrap(),
                (half.clone(), half.clone()),
                Point3::new(half.clone(), half.clone(), &half * &half),
            ),
        ];
        for (surface, (u, v), expected) in cases {
            let point = surface
                .point_at(&hypercurve::Point2::new(u, v).into())
                .unwrap();
            assert!(point.try_coordinates().is_some());
            assert!(
                point.coincides_with(&expected.into()).unwrap(),
                "{:?}",
                surface.kind()
            );
        }
    }
}
