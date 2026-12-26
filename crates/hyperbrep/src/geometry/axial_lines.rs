//! Affine charts for generators cut from cylinders and extrusions by planes.

use super::*;

impl SurfaceIntersectionCurve {
    /// Span the entire displacement range of the extrusion face.
    /// The section solver supplies an anchor at profile(u) and the
    /// authored extrusion direction. Thus the spatial line parameter
    /// is the signed coefficient v even for a nonunit direction. The
    /// unit segment maps to (u, lo + t(hi − lo)) on the extrusion.
    /// Require a plane and propagate degenerate segment errors.
    pub(crate) fn on_plane_extrusion_line(
        plane: &Surface,
        plane_first: bool,
        line: &SurfaceIntersectionLine,
        u: &Real,
        lo: &Real,
        hi: &Real,
    ) -> GeometryResult<Self> {
        let SurfaceGeometry::Plane(plane) = &plane.data.geometry else {
            return Err(GeometryError::UnsupportedIntersection);
        };
        let at = |v: &Real| line.point.clone() + line.direction.clone() * v;
        let curve = Curve3::line(at(lo), at(hi))?;
        let wall = SurfaceIntersectionPcurve::tensor_iso(
            curve.domain().clone(),
            u.clone(),
            TensorAxis::U,
            hi - lo,
            lo.clone(),
        );
        let planar = SurfaceIntersectionPcurve::plane_projection(curve.clone(), plane);
        Ok(if plane_first {
            Self::new(curve, planar, wall)
        } else {
            Self::new(curve, wall, planar)
        })
    }

    /// A native line uses the unit chart, so projecting its endpoints
    /// into a certified incident plane and lifting that segment preserves
    /// the entire parameter map. Keep this planar source for selected
    /// restrictions. Project the current segment even if the original
    /// projection refers to a longer or oppositely directed source.
    /// Decline a missing certificate and propagate projection failures.
    pub(super) fn line_in_certified_plane(&self) -> GeometryResult<Self> {
        let mut trace = self.clone();
        let mut lifted = None;
        for (certified, chart) in self
            .image_certificates
            .into_iter()
            .zip([&mut trace.first_pcurve, &mut trace.second_pcurve])
        {
            if !certified {
                continue;
            }
            let SurfaceIntersectionPcurveMapping::PlaneProjection { origin, u, v, .. } =
                &chart.mapping
            else {
                continue;
            };
            let projected = project_curve_to_plane_frame(&self.curve, origin, u, v)?
                .ok_or(GeometryError::UnsupportedSelectedEvaluation)?;
            if lifted.is_none() {
                lifted = Some(
                    Curve3::planar_image(projected.clone(), origin.clone(), u.clone(), v.clone())?
                        .retaining_parameterization_of(&self.curve)?,
                );
            }
            *chart = SurfaceIntersectionPcurve::retained_curve(projected)?;
        }
        trace.curve = lifted.ok_or(GeometryError::UnsupportedSelectedEvaluation)?;
        Ok(trace)
    }

    /// Retains a native line segment on a plane and a circular cylinder.
    ///
    /// The plane incidence, axial direction and constant radial distance prove
    /// the whole segment image. The cylinder's angle is constant and its axial
    /// coordinate is affine in the original spatial parameter. Periodic face
    /// lifts are applied later, against the actual authored trim chart. Carrier
    /// mismatches return `None`. Unresolved incidence, unavailable represented
    /// endpoints, and checked scalar failures propagate as geometry errors.
    pub(crate) fn on_plane_cylinder_line(
        curve: Curve3,
        first: &Surface,
        second: &Surface,
    ) -> GeometryResult<Option<Self>> {
        if curve.kind() != Curve3Kind::Line {
            return Ok(None);
        }
        let (plane, cylinder, cylinder_first) = match (&first.data.geometry, &second.data.geometry)
        {
            (SurfaceGeometry::Plane(plane), SurfaceGeometry::Cylinder(cylinder)) => {
                (plane, cylinder, false)
            }
            (SurfaceGeometry::Cylinder(cylinder), SurfaceGeometry::Plane(plane)) => {
                (plane, cylinder, true)
            }
            _ => return Ok(None),
        };
        let start = curve.start()?;
        let end = curve.end()?;
        let direction = &end - &start;
        let normal = plane.u.cross(&plane.v);
        let zero = |value: Real| -> GeometryResult<bool> {
            Ok(decided_order(compare_reals(
                &value,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Equal)
        };
        if !zero(normal.dot(&(&start - &plane.origin)))?
            || !zero(normal.dot(&direction))?
            || !zero(direction.cross(&cylinder.frame.z).norm_squared())?
        {
            return Ok(None);
        }
        let offset = &start - &cylinder.origin;
        let axial_start = offset.dot(&cylinder.frame.z);
        let radial = offset - cylinder.frame.z.clone() * &axial_start;
        if !zero(radial.norm_squared() - &cylinder.radius * &cylinder.radius)? {
            return Ok(None);
        }
        let angle = AngleChart::Periodic
            .atan2(radial.dot(&cylinder.frame.y), radial.dot(&cylinder.frame.x))?;
        let axial_delta = direction.dot(&cylinder.frame.z);
        let parameter_span =
            curve.domain().represented_end()? - curve.domain().represented_start()?;
        let scale = (axial_delta / parameter_span).map_err(GeometryError::Numeric)?;
        let offset = axial_start - &scale * curve.domain().represented_start()?;
        let cylinder_pcurve = SurfaceIntersectionPcurve::tensor_iso(
            curve.domain().clone(),
            angle,
            TensorAxis::U,
            scale,
            offset,
        );
        let plane_pcurve = SurfaceIntersectionPcurve::plane_projection(curve.clone(), plane);
        Ok(Some(if cylinder_first {
            Self::new(curve, cylinder_pcurve, plane_pcurve)
        } else {
            Self::new(curve, plane_pcurve, cylinder_pcurve)
        }))
    }
}

#[cfg(test)]
/// Spatial and parameter-space witnesses for plane/cylinder line traces.
mod tests {
    use super::*;

    /// Lift integer Cartesian coordinates into a represented spatial point.
    fn p(x: i32, y: i32, z: i32) -> Point3 {
        Point3::new(x.into(), y.into(), z.into())
    }

    /// Construct the radius-five cylinder about the world z axis.
    fn cylinder() -> Surface {
        Surface::cylinder(
            p(0, 0, 0),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            5.into(),
        )
        .unwrap()
    }

    /// Construct the plane of constant x with local axes along z and y.
    fn plane(x: Real) -> Surface {
        Surface::plane(
            Point3::new(x, 2.into(), 7.into()),
            Vector3::z(),
            Vector3::y(),
        )
        .unwrap()
    }

    /// Evaluate both operand pcurves at five spatial parameters and compare their world images.
    fn check(trace: &SurfaceIntersectionCurve, first: &Surface, second: &Surface) {
        let domain = trace.curve().domain();
        for numerator in 0..=4 {
            let parameter = domain.represented_start().unwrap()
                + (domain.represented_end().unwrap() - domain.represented_start().unwrap())
                    * (Real::from(numerator) / Real::from(4)).unwrap();
            let point = trace.curve().evaluate_real(&parameter).unwrap();
            for (surface, pcurve) in [
                (first, trace.first_pcurve()),
                (second, trace.second_pcurve()),
            ] {
                let uv = pcurve
                    .point_at(&Real::clone(&parameter).into())
                    .map(crate::geometry::represented_test_surface_parameter)
                    .unwrap();
                assert_eq!(
                    point3_equal(
                        &point,
                        &surface.evaluate_real(&uv).unwrap(),
                        crate::STRICT_PREDICATES
                    )
                    .value(),
                    Some(true),
                );
            }
        }
    }

    /// A nonzero radial x fixes a continuous longitude chart even when strict
    /// refinement cannot separate the y coordinate from the meridian.
    #[test]
    fn axial_longitude_keeps_both_sides_of_the_meridian() {
        let tiny: Real = "1e-2000".parse().unwrap();
        let gap = (Real::pi() + &tiny + &tiny).exp().unwrap() - (Real::pi() + tiny).exp().unwrap();
        let mut offsets = Vec::new();
        for x in [-1, 1] {
            for side in [-1, 1] {
                let y = &gap * Real::from(side);
                assert_eq!(
                    compare_reals(&y, &Real::zero(), crate::STRICT_PREDICATES).value(),
                    None
                );
                let radius = (Real::one() + &y * &y).sqrt().unwrap();
                let cylinder = Surface::cylinder(
                    Point3::origin(),
                    Vector3::x(),
                    Vector3::y(),
                    Vector3::z(),
                    radius,
                )
                .unwrap();
                let plane = plane(x.into());
                let curve = Curve3::line(
                    Point3::new(x.into(), y.clone(), 0.into()),
                    Point3::new(x.into(), y, 4.into()),
                )
                .unwrap();
                let trace =
                    SurfaceIntersectionCurve::on_plane_cylinder_line(curve, &plane, &cylinder)
                        .unwrap()
                        .unwrap();
                let uv = super::super::represented_test_surface_parameter(
                    trace.second_pcurve().point_at(&Real::one().into()).unwrap(),
                );
                assert_eq!(uv.y, Real::from(4));
                let meridian = if x > 0 { Real::zero() } else { Real::pi() };
                let expected = if x * side > 0 {
                    hyperreal::RealSign::Positive
                } else {
                    hyperreal::RealSign::Negative
                };
                offsets.push((uv.x - meridian, expected));
            }
        }
        // Stronger observations can warm the shared scalar source. Issue all
        // ordinary-policy queries before asking for the independent sign witnesses.
        for (offset, expected) in offsets {
            assert_eq!(offset.refine_sign_until(-8192), Some(expected));
        }
    }

    /// Replay both operand slots through restrictions and reversed axial traversals.
    #[test]
    fn axial_line_correspondence_retains_direction_domain_and_operand_order() {
        let cylinder = cylinder();
        for (x, y) in [(0, 5), (3, 4), (3, -4), (5, 0)] {
            let plane = plane(x.into());
            let curve = Curve3::line(p(x, y, -7), p(x, y, 13)).unwrap();
            let lower = (Real::one() / Real::from(5)).unwrap();
            let upper = (Real::from(4) / Real::from(5)).unwrap();
            for curve in [
                curve.clone(),
                curve.reversed().unwrap(),
                curve.subcurve(&lower, &upper).unwrap(),
            ] {
                for (first, second) in [(&plane, &cylinder), (&cylinder, &plane)] {
                    let trace = SurfaceIntersectionCurve::on_plane_cylinder_line(
                        curve.clone(),
                        first,
                        second,
                    )
                    .unwrap()
                    .unwrap();
                    assert_eq!(
                        trace.curve().domain().represented_start().unwrap(),
                        curve.domain().represented_start().unwrap()
                    );
                    assert_eq!(
                        trace.curve().domain().represented_end().unwrap(),
                        curve.domain().represented_end().unwrap()
                    );
                    check(&trace, first, second);
                    check(&trace.reversed().unwrap(), first, second);
                    let middle = ((curve.domain().represented_start().unwrap()
                        + curve.domain().represented_end().unwrap())
                        / Real::from(2))
                    .unwrap();
                    check(
                        &trace
                            .subcurve(curve.domain().represented_start().unwrap(), &middle)
                            .unwrap(),
                        first,
                        second,
                    );
                }
            }
        }
    }

    /// Reject a transverse chord, displaced carriers and mismatched surface families.
    #[test]
    fn axial_line_proof_rejects_endpoint_fits_and_exact_near_misses() {
        let cylinder = cylinder();
        let plane = plane(3.into());
        let delta: Real = "1e-12".parse().unwrap();
        let wrong_plane = Surface::plane(
            Point3::new(Real::from(3) + &delta, 0.into(), 0.into()),
            Vector3::y(),
            Vector3::z(),
        )
        .unwrap();
        let valid = Curve3::line(p(3, 4, 0), p(3, 4, 6)).unwrap();
        assert!(
            SurfaceIntersectionCurve::on_plane_cylinder_line(
                valid.clone(),
                &wrong_plane,
                &cylinder
            )
            .unwrap()
            .is_none()
        );
        // Both endpoints lie on the cylinder, but the chord interior does not.
        let chord = Curve3::line(p(3, -4, 0), p(3, 4, 6)).unwrap();
        let radial_miss = Curve3::line(
            Point3::new(3.into(), Real::from(4) + &delta, 0.into()),
            Point3::new(3.into(), Real::from(4) + delta, 6.into()),
        )
        .unwrap();
        let arc = Curve3::circle_arc(
            p(0, 0, 0),
            Vector3::x(),
            Vector3::y(),
            5.into(),
            Real::zero(),
            Real::pi(),
        )
        .unwrap();
        for curve in [chord, radial_miss, arc] {
            assert!(
                SurfaceIntersectionCurve::on_plane_cylinder_line(curve, &plane, &cylinder)
                    .unwrap()
                    .is_none()
            );
        }
        assert!(
            SurfaceIntersectionCurve::on_plane_cylinder_line(valid, &plane, &plane)
                .unwrap()
                .is_none()
        );
    }

    /// Check the clipped cylinder/cuboid graph for endpoint witnesses and certificates on both operands.
    #[test]
    fn axial_trim_preserves_both_endpoint_contacts_and_image_certificates() {
        use crate::boolean::{FacePairRelation, FacePairTrim};
        let source = crate::builder::cylinder(5.into(), 6.into()).unwrap();
        let tool = crate::builder::cuboid(p(0, -20, 2), p(20, 20, 4)).unwrap();
        let first = source.bodies().next().unwrap();
        let second = tool.bodies().next().unwrap();
        for (first, second) in [(first, second), (second, first)] {
            let graph = crate::boolean::intersection_graph(first, second).unwrap();
            let mut checked = 0;
            for pair in graph.intersections() {
                if !matches!(
                    pair.relation(),
                    FacePairRelation::Exact(SurfaceSurfaceIntersection::Lines(_))
                ) {
                    continue;
                }
                let FacePairTrim::SurfaceCurveFragments(fragments) = pair.trim() else {
                    continue;
                };
                for trace in fragments {
                    checked += 1;
                    for end in [false, true] {
                        let point = if end {
                            trace.curve().end()
                        } else {
                            trace.curve().start()
                        }
                        .unwrap();
                        let mut count = 0;
                        for operand in [
                            SurfaceIntersectionOperand::First,
                            SurfaceIntersectionOperand::Second,
                        ] {
                            assert!(trace.has_image_certificate(operand));
                            let contacts = if end {
                                trace.end_boundary_contacts(operand)
                            } else {
                                trace.start_boundary_contacts(operand)
                            };
                            count += contacts.len();
                            for contact in contacts {
                                assert_eq!(
                                    point3_equal(
                                        &point,
                                        contact.spatial_point().try_coordinates().unwrap(),
                                        crate::STRICT_PREDICATES
                                    )
                                    .value(),
                                    Some(true)
                                );
                                assert_eq!(
                                    point3_equal(
                                        &point,
                                        &contact
                                            .curve()
                                            .evaluate_real(contact.parameter().try_real().unwrap())
                                            .unwrap(),
                                        crate::STRICT_PREDICATES
                                    )
                                    .value(),
                                    Some(true)
                                );
                            }
                        }
                        assert!(
                            count > 0,
                            "each finite endpoint retains its boundary witness"
                        );
                    }
                }
            }
            assert!(checked >= 2);
        }
    }
}
