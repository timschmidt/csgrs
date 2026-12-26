//! Directed edge-to-pcurve parameter correspondence and whole-image agreement on a support surface.

use crate::topology::*;

#[cfg(test)]
mod tests;

impl ArenaModelBuilder {
    /// Check an unstaged edge use under strict predicates with the supplied
    /// affine, coordinate or angular correspondence. Invalid IDs and failures
    /// of endpoint or whole-image agreement retain their builder errors.
    pub(crate) fn validate_edge_image(
        &self,
        edge: EdgeId,
        direction: Direction,
        pcurve: PcurveId,
        parameter_correspondence: ParameterCorrespondence,
        surface: SurfaceId,
    ) -> Result<(), BuildError> {
        crate::context::strict(|| {
            let candidate = EdgeUse {
                edge,
                direction,
                pcurve,
                parameter_correspondence,
                image_certificate: false,
            };
            let edge = self.edge_ref(edge)?;
            self.validate_edge_use_image(
                self.curve_ref(edge.curve)?,
                edge,
                &candidate,
                self.pcurve_ref(pcurve)?,
                self.surface_ref(surface)?,
            )
        })
    }

    /// Validate every directed use of a wire on the same surface in wire order.
    pub(in crate::topology) fn validate_wire_image(
        &self,
        wire: WireId,
        surface: SurfaceId,
    ) -> Result<(), BuildError> {
        let surface = self.surface_ref(surface)?;
        let wire = self.wire_ref(wire)?;
        for edge_use_id in &wire.edge_uses {
            let edge_use = self.edge_use_ref(*edge_use_id)?;
            let edge = self.edge_ref(edge_use.edge)?;
            let curve = self.curve_ref(edge.curve)?;
            let pcurve = self.pcurve_ref(edge_use.pcurve)?;
            self.validate_edge_use_image(curve, edge, edge_use, pcurve, surface)?;
        }
        Ok(())
    }

    /// Require the supported spatial identity and containment of the retained
    /// rational UV graph in its native tensor chart. Source restrictions may
    /// use a larger interval to prove the identity.
    fn validate_edge_use_image(
        &self,
        curve: &Curve3,
        edge: &Edge,
        edge_use: &EdgeUse,
        pcurve: &Pcurve,
        surface: &Surface,
    ) -> Result<(), BuildError> {
        self.validate_edge_use_support(curve, edge, edge_use, pcurve, surface, false)?;
        if rational_tensor_graph(curve, pcurve, surface) {
            surface.validate_tensor_pcurve_domain(pcurve.curve())?;
        }
        Ok(())
    }

    /// Match the directed endpoints and dispatch to the geometric proof for
    /// this curve, chart and correspondence. An authored restriction can
    /// inherit the same parameterized identity from its complete source.
    fn validate_edge_use_support(
        &self,
        curve: &Curve3,
        edge: &Edge,
        edge_use: &EdgeUse,
        pcurve: &Pcurve,
        surface: &Surface,
        expanded_source: bool,
    ) -> Result<(), BuildError> {
        let coordinate_image = matches!(
            &edge_use.parameter_correspondence,
            ParameterCorrespondence::Coordinate { .. }
        );
        // Finite planar sources use their direct whole-image proof on planes.
        // Ordinary extrusion-side affine restrictions still require the native
        // complete-source proof below, including after a selected edge split.
        let finite_planar_image =
            curve.kind() == Curve3Kind::PlanarImage && surface.kind() == SurfaceKind::Plane;
        // A tensor image on a rational tensor face has a direct whole-definition
        // proof; its selected restriction endpoints need no scalar view.
        let tensor_image = curve.kind() == Curve3Kind::TensorImage
            && matches!(
                surface.kind(),
                SurfaceKind::RationalBezier | SurfaceKind::Plane
            );
        if !edge_use.image_certificate
            && !finite_planar_image
            && !tensor_image
            && !coordinate_image
            && let Some((source, _, _)) = pcurve.curve().source_restriction()
        {
            // The trim's exact endpoint map is checked independently. The
            // complete authored image is then certified by the native validator;
            // restriction cannot change that image agreement. No proof flag or
            // sampled approximation is accepted from an archive.
            let expected = match edge_use.direction {
                Direction::Forward => [edge.domain.start(), edge.domain.end()],
                Direction::Reversed => [edge.domain.end(), edge.domain.start()],
            };
            for (index, (local, expected)) in [pcurve.start_parameter(), pcurve.end_parameter()]
                .into_iter()
                .zip(expected)
                .enumerate()
            {
                let mapped = edge_use.parameter_correspondence.edge_parameter(
                    pcurve,
                    &edge.domain,
                    edge_use.direction,
                    &local,
                )?;
                if mapped.compare(expected)? != std::cmp::Ordering::Equal {
                    return Err(BuildError::ParameterCorrespondenceMismatch {
                        endpoint: if index == 0 {
                            Endpoint::Start
                        } else {
                            Endpoint::End
                        },
                    });
                }
            }
            let ParameterCorrespondence::Affine { scale, offset, .. } =
                &edge_use.parameter_correspondence
            else {
                return Err(GeometryError::UnsupportedPcurveContour.into());
            };
            let source = Pcurve::new(source.clone());
            let start: Parameter = (scale * source.represented_start()? + offset).into();
            let end: Parameter = (scale * source.represented_end()? + offset).into();
            let mut source_edge = edge.clone();
            let mut source_use = edge_use.clone();
            if start.compare(&end)? == std::cmp::Ordering::Less {
                source_edge.domain = ParameterRange::new(start, end)?;
                source_use.direction = Direction::Forward;
            } else {
                source_edge.domain = ParameterRange::new(end, start)?;
                source_use.direction = Direction::Reversed;
            }
            return match self.validate_edge_use_support(
                curve,
                &source_edge,
                &source_use,
                &source,
                surface,
                true,
            ) {
                // The full source can leave a bounded affine patch before the
                // retained trim. The parameter plane proves the spatial identity
                // there, while the caller checks the trim against the real chart.
                Err(BuildError::Geometry(GeometryError::SurfaceParameterOutsideDomain))
                    if matches!(
                        (curve.kind(), source.kind()),
                        (Curve3Kind::RationalBezier, CurveFamily2::RationalBezier)
                            | (Curve3Kind::Nurbs, CurveFamily2::Nurbs)
                    ) && let Some(plane) = surface.affine_parameter_plane()? =>
                {
                    self.validate_planar_spline_image(
                        curve,
                        &source_edge,
                        &source_use,
                        &source,
                        &plane,
                    )
                }
                result => result,
            };
        }
        let inherited_image = edge_use.image_certificate;
        let planar_image_proof = matches!(
            (
                curve.kind(),
                surface.kind(),
                &edge_use.parameter_correspondence
            ),
            (
                Curve3Kind::PlanarImage,
                SurfaceKind::Plane,
                ParameterCorrespondence::Affine { .. },
            ) | (
                Curve3Kind::TensorImage,
                SurfaceKind::RationalBezier,
                ParameterCorrespondence::Affine { .. },
            ) | (
                Curve3Kind::TensorImage,
                SurfaceKind::Plane,
                ParameterCorrespondence::Affine { .. },
            )
        );
        let complete_image_certificate_subsumes_endpoint_sampling = matches!(
            (
                curve.kind(),
                pcurve.kind(),
                surface.kind(),
                &edge_use.parameter_correspondence,
            ),
            (
                Curve3Kind::CircleArc,
                CurveFamily2::Line,
                SurfaceKind::Cylinder
                    | SurfaceKind::Sphere
                    | SurfaceKind::Cone
                    | SurfaceKind::Torus,
                ParameterCorrespondence::Affine { .. },
            ) | (
                Curve3Kind::Line,
                CurveFamily2::Line,
                SurfaceKind::Cylinder,
                ParameterCorrespondence::Affine { .. },
            ) | (
                Curve3Kind::CircleArc,
                CurveFamily2::CircularArc,
                SurfaceKind::Plane,
                ParameterCorrespondence::AngularSweep,
            )
        );

        let pcurve_parameters = [pcurve.start_parameter(), pcurve.end_parameter()];
        let expected_edge_parameters = match edge_use.direction {
            Direction::Forward => [edge.domain.start(), edge.domain.end()],
            Direction::Reversed => [edge.domain.end(), edge.domain.start()],
        };
        for (index, (pcurve_parameter, expected_edge_parameter)) in pcurve_parameters
            .into_iter()
            .zip(expected_edge_parameters)
            .enumerate()
        {
            let endpoint = if index == 0 {
                Endpoint::Start
            } else {
                Endpoint::End
            };
            let edge_parameter = edge_use.parameter_correspondence.edge_parameter(
                pcurve,
                &edge.domain,
                edge_use.direction,
                &pcurve_parameter,
            )?;
            if edge_parameter.compare(expected_edge_parameter)? != std::cmp::Ordering::Equal {
                return Err(BuildError::ParameterCorrespondenceMismatch { endpoint });
            }
            if inherited_image || planar_image_proof || coordinate_image {
                // A retained planar source can have selected endpoints with no
                // scalar view. The mandatory whole-image proof below implies
                // endpoint agreement after the exact chart check above.
                continue;
            }
            let edge_point = curve.point_at(&edge_parameter)?;
            let surface_parameter = pcurve.point_at(&pcurve_parameter)?;
            let surface_point = match surface.point_at(&surface_parameter) {
                // The original rational graph can extend outside the chart.
                // When its affine map spans the entire spatial source, the
                // native graph identity below proves agreement on the trim.
                // The outer check admits only the UV actually used by this edge.
                Err(GeometryError::SurfaceParameterOutsideDomain)
                    if expanded_source
                        && rational_tensor_graph(curve, pcurve, surface)
                        && edge.domain.start().compare(curve.domain().start())?.is_eq()
                        && edge.domain.end().compare(curve.domain().end())?.is_eq() =>
                {
                    continue;
                }
                result => result?,
            };
            if !complete_image_certificate_subsumes_endpoint_sampling
                && !edge_point.coincides_with(&surface_point)?
            {
                return Err(BuildError::EdgeUseImageMismatch { endpoint });
            }
        }
        if inherited_image {
            return Ok(());
        }

        if coordinate_image {
            return self.validate_coordinate_surface_image(curve, edge_use, pcurve, surface);
        }

        match (
            curve.kind(),
            pcurve.kind(),
            surface.kind(),
            &edge_use.parameter_correspondence,
        ) {
            (
                Curve3Kind::PlanarImage,
                _,
                SurfaceKind::Plane,
                ParameterCorrespondence::Affine { .. },
            ) => {
                self.validate_planar_curve_image(curve, edge, edge_use, pcurve, surface)?;
            }
            (
                Curve3Kind::TensorImage,
                _,
                SurfaceKind::RationalBezier,
                ParameterCorrespondence::Affine { .. },
            ) => {
                self.validate_tensor_curve_image(curve, edge_use, pcurve, surface)?;
            }
            (
                Curve3Kind::TensorImage,
                _,
                SurfaceKind::Plane,
                ParameterCorrespondence::Affine { scale, offset },
            ) if surface.certifies_tensor_section_image(
                curve,
                pcurve.curve(),
                scale,
                offset,
            )? => {}
            (
                Curve3Kind::TensorImage,
                CurveFamily2::RationalQuadraticBezier | CurveFamily2::RationalBezier,
                SurfaceKind::Plane,
                ParameterCorrespondence::Affine { .. },
            ) => {
                // A tensor image of a whole iso-line is exactly the tensor's
                // iso-curve, whose planar spline image proof applies.
                let iso = curve
                    .tensor_image_as_iso_curve()?
                    .ok_or(BuildError::EdgeUseSupportMismatch)?;
                self.validate_planar_spline_image(&iso, edge, edge_use, pcurve, surface)?;
            }
            (
                Curve3Kind::Line,
                CurveFamily2::Line,
                SurfaceKind::Plane,
                ParameterCorrespondence::Affine { .. },
            ) => {
                // Both composed images are affine. Exact endpoint equality
                // therefore certifies the complete interval.
            }
            (
                Curve3Kind::CircleArc,
                CurveFamily2::CircularArc,
                SurfaceKind::Plane,
                ParameterCorrespondence::AngularSweep,
            ) => {
                self.validate_planar_circle_image(curve, edge, edge_use, pcurve, surface)?;
            }
            (
                Curve3Kind::RationalBezier,
                CurveFamily2::RationalQuadraticBezier | CurveFamily2::RationalBezier,
                SurfaceKind::Plane,
                ParameterCorrespondence::Affine { .. },
            )
            | (
                Curve3Kind::Nurbs,
                CurveFamily2::Nurbs,
                SurfaceKind::Plane,
                ParameterCorrespondence::Affine { .. },
            ) => {
                self.validate_planar_spline_image(curve, edge, edge_use, pcurve, surface)?;
            }
            (
                Curve3Kind::Line,
                CurveFamily2::Line,
                SurfaceKind::Cylinder,
                ParameterCorrespondence::Affine { .. },
            ) => self.validate_cylinder_axial_line_image(curve, edge, edge_use, pcurve, surface)?,
            (
                Curve3Kind::CircleArc,
                CurveFamily2::Line,
                SurfaceKind::Cylinder,
                ParameterCorrespondence::Affine { .. },
            ) => {
                self.validate_cylinder_circle_image(curve, edge, edge_use, pcurve, surface)?;
            }
            (
                Curve3Kind::CircleArc,
                CurveFamily2::Line,
                SurfaceKind::Sphere,
                ParameterCorrespondence::Affine { .. },
            ) => {
                self.validate_sphere_circle_image(curve, edge, edge_use, pcurve, surface)?;
            }
            (
                Curve3Kind::CircleArc,
                CurveFamily2::Line,
                SurfaceKind::Torus,
                ParameterCorrespondence::Affine { .. },
            ) => {
                self.validate_torus_circle_image(curve, edge, edge_use, pcurve, surface)?;
            }
            (
                Curve3Kind::Line,
                CurveFamily2::Line,
                SurfaceKind::Cone,
                ParameterCorrespondence::Affine { .. },
            ) => self.validate_cone_generator_image(pcurve)?,
            (
                Curve3Kind::CircleArc,
                CurveFamily2::Line,
                SurfaceKind::Cone,
                ParameterCorrespondence::Affine { .. },
            ) => {
                self.validate_cone_circle_image(curve, edge, edge_use, pcurve, surface)?;
            }
            (
                Curve3Kind::Line,
                CurveFamily2::Line,
                SurfaceKind::Extrusion,
                ParameterCorrespondence::Affine { .. },
            ) => self.validate_extrusion_line_image(pcurve, surface)?,
            (
                Curve3Kind::CircleArc
                | Curve3Kind::EllipseArc
                | Curve3Kind::RationalBezier
                | Curve3Kind::Nurbs
                | Curve3Kind::PlanarImage,
                CurveFamily2::Line,
                SurfaceKind::Extrusion,
                ParameterCorrespondence::Affine { .. },
            ) => {
                self.validate_extrusion_profile_image(curve, edge, edge_use, pcurve, surface)?;
            }
            (
                Curve3Kind::Line,
                CurveFamily2::Line,
                SurfaceKind::Revolution,
                ParameterCorrespondence::Affine { .. },
            )
            | (
                Curve3Kind::EllipseArc | Curve3Kind::RationalBezier,
                CurveFamily2::Line,
                SurfaceKind::Revolution,
                ParameterCorrespondence::Affine { .. },
            )
            | (
                Curve3Kind::Nurbs,
                CurveFamily2::Line,
                SurfaceKind::Revolution,
                ParameterCorrespondence::Affine { .. },
            ) => self.validate_revolution_meridian_image(curve, edge, edge_use, pcurve, surface)?,
            (
                Curve3Kind::CircleArc,
                CurveFamily2::Line,
                SurfaceKind::Revolution,
                ParameterCorrespondence::Affine { .. },
            ) => {
                let line = pcurve
                    .line_segment()
                    .ok_or(GeometryError::UnsupportedPcurveContour)?;
                if real_values_equal(line.start().x(), line.end().x())? {
                    self.validate_revolution_meridian_image(
                        curve, edge, edge_use, pcurve, surface,
                    )?;
                } else {
                    self.validate_revolution_circle_image(curve, edge, edge_use, pcurve, surface)?;
                }
            }
            (
                Curve3Kind::RationalBezier,
                CurveFamily2::Line,
                SurfaceKind::RationalBezier,
                ParameterCorrespondence::Affine { .. },
            )
            | (
                Curve3Kind::RationalBezier,
                CurveFamily2::Line,
                SurfaceKind::Nurbs,
                ParameterCorrespondence::Affine { .. },
            )
            | (
                Curve3Kind::Line,
                CurveFamily2::Line,
                SurfaceKind::RationalBezier,
                ParameterCorrespondence::Affine { .. },
            )
            | (
                Curve3Kind::Nurbs,
                CurveFamily2::Line,
                SurfaceKind::Nurbs,
                ParameterCorrespondence::Affine { .. },
            )
            | (
                Curve3Kind::Line,
                CurveFamily2::Line,
                SurfaceKind::Nurbs,
                ParameterCorrespondence::Affine { .. },
            ) => {
                self.validate_tensor_surface_iso_image(curve, edge, edge_use, pcurve, surface)?;
            }
            (
                Curve3Kind::RationalBezier,
                CurveFamily2::RationalBezier,
                SurfaceKind::RationalBezier,
                ParameterCorrespondence::Affine { .. },
            )
            | (
                Curve3Kind::PlanarImage,
                CurveFamily2::ImplicitPolynomial,
                SurfaceKind::RationalBezier,
                ParameterCorrespondence::Affine { .. },
            ) => {
                self.validate_rational_tensor_graph_image(curve, edge, edge_use, pcurve, surface)?;
            }
            (
                Curve3Kind::PlanarImage,
                CurveFamily2::ImplicitPolynomial,
                SurfaceKind::Nurbs,
                ParameterCorrespondence::Affine { scale, offset },
            ) if surface.certifies_polynomial_section_image(
                curve,
                pcurve.curve(),
                scale,
                offset,
            )? => {}
            (
                Curve3Kind::RationalBezier,
                CurveFamily2::RationalBezier,
                SurfaceKind::Nurbs,
                ParameterCorrespondence::Affine { .. },
            ) => {
                self.validate_rational_tensor_graph_image(curve, edge, edge_use, pcurve, surface)?;
            }
            (
                Curve3Kind::Nurbs,
                CurveFamily2::Nurbs,
                SurfaceKind::RationalBezier,
                ParameterCorrespondence::Affine { .. },
            ) => {
                self.validate_rational_tensor_graph_image(curve, edge, edge_use, pcurve, surface)?;
            }
            (
                Curve3Kind::Nurbs,
                CurveFamily2::RationalBezier,
                SurfaceKind::Nurbs,
                ParameterCorrespondence::Affine { .. },
            )
            | (
                Curve3Kind::Nurbs,
                CurveFamily2::Nurbs,
                SurfaceKind::Nurbs,
                ParameterCorrespondence::Affine { .. },
            ) => {
                self.validate_nurbs_tensor_graph_image(curve, edge_use, pcurve, surface)?;
            }
            _ => {
                return Err(BuildError::UnsupportedEdgeUseAgreement {
                    curve: curve.kind(),
                    pcurve: pcurve.kind(),
                    surface: surface.kind(),
                });
            }
        }
        Ok(())
    }

    /// Lift the supplied rational spline through the plane frame and compare
    /// its homogeneous parameterization with the mapped spatial edge interval.
    /// Bézier subdivision rebases the trim while a spline retains its knot chart.
    pub(in crate::topology) fn validate_planar_spline_image(
        &self,
        curve: &Curve3,
        edge: &Edge,
        edge_use: &EdgeUse,
        pcurve: &Pcurve,
        surface: &Surface,
    ) -> Result<(), BuildError> {
        let ParameterCorrespondence::Affine { scale, offset } = &edge_use.parameter_correspondence
        else {
            return Err(BuildError::EdgeUseSupportMismatch);
        };
        let (Some(origin), Some((u, v))) = (surface.plane_origin(), surface.plane_directions())
        else {
            return Err(BuildError::EdgeUseSupportMismatch);
        };
        let expected = crate::geometry::lift_curve_from_plane_frame_with_affine_parameter(
            pcurve.curve(),
            origin,
            u,
            v,
            scale,
            offset,
        )?
        .ok_or(BuildError::EdgeUseSupportMismatch)?;
        // Native subdivision may rebase a Bezier pcurve to [0,1], while a
        // NURBS keeps its knot chart. Compare the actual edge interval with
        // the lift in its mapped chart, not with the whole spatial source.
        // Selected restrictions reach here through their authored source and
        // the independently checked source-domain map above.
        let actual = curve.subcurve(
            edge.domain.represented_start()?,
            edge.domain.represented_end()?,
        )?;
        if curve_parameterizations_equal(&actual, &expected)? {
            Ok(())
        } else {
            Err(BuildError::EdgeUseSupportMismatch)
        }
    }
}

/// Rational graph uses whose spatial proof must also respect a bounded tensor chart.
fn rational_tensor_graph(curve: &Curve3, pcurve: &Pcurve, surface: &Surface) -> bool {
    matches!(
        surface.kind(),
        SurfaceKind::RationalBezier | SurfaceKind::Nurbs
    ) && matches!(curve.kind(), Curve3Kind::RationalBezier | Curve3Kind::Nurbs)
        && matches!(
            pcurve.kind(),
            CurveFamily2::RationalBezier | CurveFamily2::Nurbs
        )
}
