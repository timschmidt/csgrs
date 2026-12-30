//! Whole-edge image certificates for rational tensor patches and their native knot charts.

use crate::topology::*;

impl ArenaModelBuilder {
    /// Verify a selected planar section, an affine chart lift, a bilinear composition,
    /// or a rational graph along either ruling axis. Preserve geometric failures.
    pub(in crate::topology) fn validate_rational_tensor_graph_image(
        &self,
        curve: &Curve3,
        edge: &Edge,
        edge_use: &EdgeUse,
        pcurve: &Pcurve,
        surface: &Surface,
    ) -> Result<(), BuildError> {
        if let Some((scale, offset)) = edge_use.parameter_correspondence.affine_coefficients()
            && surface.certifies_polynomial_section_image(curve, pcurve.curve(), scale, offset)?
        {
            return Ok(());
        }
        if self.validate_affine_bilinear_inverse_pcurve(curve, edge, edge_use, pcurve, surface)? {
            return Ok(());
        }
        if self.validate_affine_tensor_parameter_image(curve, edge_use, pcurve, surface)? {
            return Ok(());
        }
        if let SurfaceExactData::Nurbs {
            u_degree,
            v_degree,
            control_points: surface_points,
            weights: surface_weights,
            u_knots,
            v_knots,
        } = surface.exact_data()
            && u_degree == 1
            && v_degree == 1
            && surface_points.len() == 2
            && surface_points
                .iter()
                .zip(&surface_weights)
                .all(|(points, weights)| points.len() == 2 && weights.len() == 2)
        {
            let oriented_pcurve = match edge_use.direction {
                Direction::Forward => pcurve.clone(),
                Direction::Reversed => pcurve.reversed()?,
            };
            let normalized = normalize_single_span_nurbs_pcurve(
                oriented_pcurve.curve(),
                &u_knots[1],
                &u_knots[2],
                &v_knots[1],
                &v_knots[2],
            )?;
            if let Some(expected) =
                rational_bilinear_parameter_curve(&surface_points, &surface_weights, &normalized)?
                && curve_parameterizations_equal(curve, &expected)?
            {
                return Ok(());
            }
            return Err(BuildError::EdgeUseSupportMismatch);
        }
        let SurfaceExactData::RationalBezier {
            control_points: surface_points,
            weights: surface_weights,
        } = surface.exact_data()
        else {
            return Err(BuildError::EdgeUseSupportMismatch);
        };
        let Curve3ExactData::RationalBezier {
            control_points: curve_points,
            weights: curve_weights,
        } = curve.exact_data()
        else {
            return Err(BuildError::EdgeUseSupportMismatch);
        };
        let oriented_pcurve = match edge_use.direction {
            Direction::Forward => pcurve.clone(),
            Direction::Reversed => pcurve.reversed()?,
        };
        if let Some(expected) = rational_bilinear_parameter_curve(
            &surface_points,
            &surface_weights,
            oriented_pcurve.curve(),
        )? && curve_parameterizations_equal(curve, &expected)?
        {
            return Ok(());
        }
        if surface_points
            .iter()
            .zip(&surface_weights)
            .all(|(points, weights)| points.len() == 2 && weights.len() == 2)
        {
            let trimmed = self.trim_rational_tensor_profile(
                &surface_points,
                &surface_weights,
                edge_use,
                pcurve,
                SurfaceIsoAxis::V,
            )?;
            match self.validate_tensor_graph_controls(
                &curve_points,
                &curve_weights,
                &trimmed.points,
                &trimmed.weights,
                edge_use,
                pcurve,
                &trimmed.start,
                &(&trimmed.end - &trimmed.start),
                &Real::one(),
                &Real::zero(),
                SurfaceIsoAxis::V,
            ) {
                Ok(()) => {
                    return validate_authored_rulings(
                        curve,
                        edge_use,
                        pcurve,
                        surface,
                        SurfaceIsoAxis::V,
                        &surface_points,
                        &surface_weights,
                        &[],
                    );
                }
                Err(BuildError::EdgeUseSupportMismatch) => {}
                Err(error) => return Err(error),
            }
        }
        let Some((transposed_points, transposed_weights)) =
            transpose_two_row_tensor(&surface_points, &surface_weights)
        else {
            return Err(BuildError::EdgeUseSupportMismatch);
        };
        let trimmed = self.trim_rational_tensor_profile(
            &transposed_points,
            &transposed_weights,
            edge_use,
            pcurve,
            SurfaceIsoAxis::U,
        )?;
        self.validate_tensor_graph_controls(
            &curve_points,
            &curve_weights,
            &trimmed.points,
            &trimmed.weights,
            edge_use,
            pcurve,
            &trimmed.start,
            &(&trimmed.end - &trimmed.start),
            &Real::one(),
            &Real::zero(),
            SurfaceIsoAxis::U,
        )?;
        validate_authored_rulings(
            curve,
            edge_use,
            pcurve,
            surface,
            SurfaceIsoAxis::U,
            &transposed_points,
            &transposed_weights,
            &[],
        )
    }

    /// Invert an affine bilinear chart on the directed edge trim and compare its
    /// homogeneous pcurve with the supplied chart. The trim needs represented limits.
    pub(in crate::topology) fn validate_affine_bilinear_inverse_pcurve(
        &self,
        curve: &Curve3,
        edge: &Edge,
        edge_use: &EdgeUse,
        pcurve: &Pcurve,
        surface: &Surface,
    ) -> Result<bool, BuildError> {
        let restricted = curve.subcurve(
            (edge.domain.start())
                .try_real()
                .ok_or(crate::GeometryError::UnrepresentableParameter)?,
            (edge.domain.end())
                .try_real()
                .ok_or(crate::GeometryError::UnrepresentableParameter)?,
        )?;
        let directed = match edge_use.direction {
            Direction::Forward => restricted,
            Direction::Reversed => restricted.reversed()?,
        };
        let Some(expected) = surface.affine_bilinear_inverse_pcurve(&directed)? else {
            return Ok(false);
        };
        validate_projective_pcurve_equal(pcurve.curve(), &expected)?;
        Ok(true)
    }

    /// Certify an affine lift or a degree-one ruling with a matching spline profile.
    /// Match the trimmed native knots and account for the other axis’s knot range.
    pub(in crate::topology) fn validate_nurbs_tensor_graph_image(
        &self,
        curve: &Curve3,
        edge_use: &EdgeUse,
        pcurve: &Pcurve,
        surface: &Surface,
    ) -> Result<(), BuildError> {
        if self.validate_affine_tensor_parameter_image(curve, edge_use, pcurve, surface)? {
            return Ok(());
        }
        let SurfaceExactData::Nurbs {
            u_degree,
            v_degree,
            control_points: surface_points,
            weights: surface_weights,
            u_knots,
            v_knots,
            ..
        } = surface.exact_data()
        else {
            return Err(BuildError::EdgeUseSupportMismatch);
        };
        let Curve3ExactData::Nurbs {
            degree,
            control_points: curve_points,
            weights: curve_weights,
            knots: curve_knots,
        } = curve.exact_data()
        else {
            return Err(BuildError::EdgeUseSupportMismatch);
        };
        if u_degree == 1
            && degree == v_degree
            && !surface_points.is_empty()
            && surface_points
                .iter()
                .zip(&surface_weights)
                .all(|(points, weights)| points.len() == 2 && weights.len() == 2)
        {
            let trimmed = self.trim_nurbs_tensor_profile(
                degree,
                &v_knots,
                &surface_points,
                &surface_weights,
                edge_use,
                pcurve,
                SurfaceIsoAxis::V,
            )?;
            let coefficient_offset = u_knots[u_degree].clone();
            let coefficient_scale = &u_knots[surface_points[0].len()] - &coefficient_offset;
            if real_slices_equal(&curve_knots, &trimmed.knots)? {
                match self.validate_nurbs_tensor_graph_controls(
                    degree,
                    &trimmed.knots,
                    &curve_points,
                    &curve_weights,
                    &trimmed.points,
                    &trimmed.weights,
                    edge_use,
                    pcurve,
                    &coefficient_scale,
                    &coefficient_offset,
                    SurfaceIsoAxis::V,
                ) {
                    Ok(()) => {
                        return validate_authored_rulings(
                            curve,
                            edge_use,
                            pcurve,
                            surface,
                            SurfaceIsoAxis::V,
                            &surface_points,
                            &surface_weights,
                            &v_knots,
                        );
                    }
                    Err(BuildError::EdgeUseSupportMismatch) => {}
                    Err(error) => return Err(error),
                }
            }
        }
        if v_degree != 1
            || degree != u_degree
            || surface_points.len() != 2
            || surface_points
                .iter()
                .zip(&surface_weights)
                .any(|(points, weights)| points.is_empty() || points.len() != weights.len())
        {
            return Err(BuildError::EdgeUseSupportMismatch);
        }
        let Some((transposed_points, transposed_weights)) =
            transpose_two_row_tensor(&surface_points, &surface_weights)
        else {
            return Err(BuildError::EdgeUseSupportMismatch);
        };
        let trimmed = self.trim_nurbs_tensor_profile(
            degree,
            &u_knots,
            &transposed_points,
            &transposed_weights,
            edge_use,
            pcurve,
            SurfaceIsoAxis::U,
        )?;
        if !real_slices_equal(&curve_knots, &trimmed.knots)? {
            return Err(BuildError::EdgeUseSupportMismatch);
        }
        let coefficient_offset = v_knots[v_degree].clone();
        let coefficient_scale = &v_knots[surface_points.len()] - &coefficient_offset;
        self.validate_nurbs_tensor_graph_controls(
            degree,
            &trimmed.knots,
            &curve_points,
            &curve_weights,
            &trimmed.points,
            &trimmed.weights,
            edge_use,
            pcurve,
            &coefficient_scale,
            &coefficient_offset,
            SurfaceIsoAxis::U,
        )?;
        validate_authored_rulings(
            curve,
            edge_use,
            pcurve,
            surface,
            SurfaceIsoAxis::U,
            &transposed_points,
            &transposed_weights,
            &u_knots,
        )
    }

    /// Lift the pcurve through a proved affine parameter plane and compare the
    /// spatial parameterizations under the supplied affine edge correspondence.
    pub(in crate::topology) fn validate_affine_tensor_parameter_image(
        &self,
        curve: &Curve3,
        edge_use: &EdgeUse,
        pcurve: &Pcurve,
        surface: &Surface,
    ) -> Result<bool, BuildError> {
        let Some(parameter_plane) = surface.affine_parameter_plane()? else {
            return Ok(false);
        };
        let Some((scale, offset)) = edge_use.parameter_correspondence.affine_coefficients() else {
            return Ok(false);
        };
        let origin = parameter_plane
            .plane_origin()
            .expect("affine parameter certificate is a plane");
        let (u, v) = parameter_plane
            .plane_directions()
            .expect("affine parameter certificate is a plane");
        let Some(expected) = crate::geometry::lift_curve_from_plane_frame_with_affine_parameter(
            pcurve.curve(),
            origin,
            u,
            v,
            scale,
            offset,
        )?
        else {
            return Ok(false);
        };
        curve_parameterizations_equal(curve, &expected)
    }

    /// Recover the two represented profile coordinates in edge order. A graph
    /// trim needs a strictly increasing interval in the chosen profile axis.
    pub(in crate::topology) fn tensor_graph_profile_interval(
        &self,
        edge_use: &EdgeUse,
        pcurve: &Pcurve,
        profile_axis: SurfaceIsoAxis,
    ) -> Result<(Real, Real), BuildError> {
        let oriented = match edge_use.direction {
            Direction::Forward => pcurve.clone(),
            Direction::Reversed => pcurve.reversed()?,
        };
        let start = oriented.curve().start();
        let end = oriented.curve().end();
        let (start, end) = match profile_axis {
            SurfaceIsoAxis::U => (
                (start)
                    .coordinates()
                    .ok_or(GeometryError::UnsupportedPcurveContour)?
                    .x(),
                (end)
                    .coordinates()
                    .ok_or(GeometryError::UnsupportedPcurveContour)?
                    .x(),
            ),
            SurfaceIsoAxis::V => (
                (start)
                    .coordinates()
                    .ok_or(GeometryError::UnsupportedPcurveContour)?
                    .y(),
                (end)
                    .coordinates()
                    .ok_or(GeometryError::UnsupportedPcurveContour)?
                    .y(),
            ),
        };
        if decided_model_order(compare_reals(start, end, crate::STRICT_PREDICATES))?
            != std::cmp::Ordering::Less
        {
            return Err(BuildError::EdgeUseSupportMismatch);
        }
        Ok((start.clone(), end.clone()))
    }

    /// Trim the first column to the graph interval and form a candidate translation
    /// net. Acceptance also checks the other authored column on the retained graph.
    pub(in crate::topology) fn trim_rational_tensor_profile(
        &self,
        surface_points: &[Vec<Point3>],
        surface_weights: &[Vec<Real>],
        edge_use: &EdgeUse,
        pcurve: &Pcurve,
        profile_axis: SurfaceIsoAxis,
    ) -> Result<TrimmedRationalTensorProfile, BuildError> {
        let (start, end) = self.tensor_graph_profile_interval(edge_use, pcurve, profile_axis)?;
        let profile = Curve3::rational_bezier(
            surface_points.iter().map(|row| row[0].clone()).collect(),
            surface_weights.iter().map(|row| row[0].clone()).collect(),
        )?
        .subcurve(&start, &end)?;
        let Curve3ExactData::RationalBezier {
            control_points,
            weights,
        } = profile.exact_data()
        else {
            return Err(BuildError::EdgeUseSupportMismatch);
        };
        let direction = &surface_points[0][1] - &surface_points[0][0];
        Ok(TrimmedRationalTensorProfile {
            points: translation_tensor_rows(&control_points, &direction),
            weights: crate::geometry::duplicated_tensor_weights(&weights)?,
            start,
            end,
        })
    }

    #[allow(clippy::too_many_arguments)]
    /// Trim the first spline column in its native knot chart and build the candidate
    /// translated rows. The graph validator checks these against the authored rulings.
    pub(in crate::topology) fn trim_nurbs_tensor_profile(
        &self,
        degree: usize,
        knots: &[Real],
        surface_points: &[Vec<Point3>],
        surface_weights: &[Vec<Real>],
        edge_use: &EdgeUse,
        pcurve: &Pcurve,
        profile_axis: SurfaceIsoAxis,
    ) -> Result<TrimmedNurbsTensorProfile, BuildError> {
        let (start, end) = self.tensor_graph_profile_interval(edge_use, pcurve, profile_axis)?;
        let profile = Curve3::nurbs(
            degree,
            surface_points.iter().map(|row| row[0].clone()).collect(),
            surface_weights.iter().map(|row| row[0].clone()).collect(),
            knots.to_vec(),
        )?
        .subcurve(&start, &end)?;
        let Curve3ExactData::Nurbs {
            control_points,
            weights,
            knots,
            ..
        } = profile.exact_data()
        else {
            return Err(BuildError::EdgeUseSupportMismatch);
        };
        let direction = &surface_points[0][1] - &surface_points[0][0];
        Ok(TrimmedNurbsTensorProfile {
            points: translation_tensor_rows(&control_points, &direction),
            weights: crate::geometry::duplicated_tensor_weights(&weights)?,
            knots,
        })
    }

    #[allow(clippy::too_many_arguments)]
    /// Recover the scalar displacement in the candidate translation net and compare
    /// its degree-elevated parameter graph with the directed spline pcurve.
    pub(in crate::topology) fn validate_nurbs_tensor_graph_controls(
        &self,
        degree: usize,
        knots: &[Real],
        curve_points: &[Point3],
        curve_weights: &[Real],
        surface_points: &[Vec<Point3>],
        surface_weights: &[Vec<Real>],
        edge_use: &EdgeUse,
        pcurve: &Pcurve,
        coefficient_scale: &Real,
        coefficient_offset: &Real,
        profile_axis: SurfaceIsoAxis,
    ) -> Result<(), BuildError> {
        let coefficients = self.validate_tensor_graph_spatial_controls(
            curve_points,
            curve_weights,
            surface_points,
            surface_weights,
        )?;
        let graph_coefficients = coefficients
            .iter()
            .map(|coefficient| coefficient_offset + coefficient_scale * coefficient)
            .collect::<Vec<_>>();
        let expected = materialize_nurbs_parameter_graph(
            degree,
            &graph_coefficients,
            &surface_weights
                .iter()
                .map(|weights| weights[0].clone())
                .collect::<Vec<_>>(),
            knots,
            profile_axis,
        )?;
        let oriented_pcurve = match edge_use.direction {
            Direction::Forward => pcurve.clone(),
            Direction::Reversed => pcurve.reversed()?,
        };
        validate_projective_pcurve_equal(oriented_pcurve.curve(), &expected)
    }

    #[allow(clippy::too_many_arguments)]
    /// Check the spatial controls and the degree-elevated rational graph encoding the
    /// displacement over the specified affine interval, up to projective gauge.
    pub(in crate::topology) fn validate_tensor_graph_controls(
        &self,
        curve_points: &[Point3],
        curve_weights: &[Real],
        surface_points: &[Vec<Point3>],
        surface_weights: &[Vec<Real>],
        edge_use: &EdgeUse,
        pcurve: &Pcurve,
        parameter_start: &Real,
        parameter_span: &Real,
        coefficient_scale: &Real,
        coefficient_offset: &Real,
        profile_axis: SurfaceIsoAxis,
    ) -> Result<(), BuildError> {
        let coefficients = self.validate_tensor_graph_spatial_controls(
            curve_points,
            curve_weights,
            surface_points,
            surface_weights,
        )?;
        let oriented_pcurve = match edge_use.direction {
            Direction::Forward => pcurve.clone(),
            Direction::Reversed => pcurve.reversed()?,
        };
        let Some(CurveGeometry2::RationalBezier(graph)) = oriented_pcurve.curve().geometry() else {
            return Err(BuildError::EdgeUseSupportMismatch);
        };
        let graph_coefficients = coefficients
            .iter()
            .map(|coefficient| coefficient_offset + coefficient_scale * coefficient)
            .collect::<Vec<_>>();
        let (expected_points, expected_weights) = rational_tensor_graph_controls(
            &surface_weights
                .iter()
                .map(|weights| weights[0].clone())
                .collect::<Vec<_>>(),
            &graph_coefficients,
            parameter_start,
            parameter_span,
            profile_axis,
        )?;
        validate_rational_pcurve_controls(graph, &expected_points, &expected_weights)
    }

    /// Recover each spatial control’s displacement along one nonzero ruling.
    /// Require the translated control rows and one common spatial weight gauge.
    pub(in crate::topology) fn validate_tensor_graph_spatial_controls(
        &self,
        curve_points: &[Point3],
        curve_weights: &[Real],
        surface_points: &[Vec<Point3>],
        surface_weights: &[Vec<Real>],
    ) -> Result<Vec<Real>, BuildError> {
        if surface_points.is_empty()
            || surface_points.len() != surface_weights.len()
            || surface_points
                .iter()
                .zip(surface_weights)
                .any(|(points, weights)| points.len() != 2 || weights.len() != 2)
        {
            return Err(BuildError::EdgeUseSupportMismatch);
        }
        for weights in surface_weights {
            if !real_values_equal(&weights[0], &weights[1])? {
                return Err(BuildError::EdgeUseSupportMismatch);
            }
        }
        let direction = &surface_points[0][1] - &surface_points[0][0];
        let direction_axis = (0..3)
            .find_map(|axis| {
                match compare_reals(&direction.0[axis], &Real::zero(), crate::STRICT_PREDICATES) {
                    PredicateOutcome::Decided {
                        value: std::cmp::Ordering::Equal,
                        ..
                    } => None,
                    PredicateOutcome::Decided { .. } => Some(Ok(axis)),
                    PredicateOutcome::Unknown { needed, stage } => Some(Err(BuildError::Geometry(
                        GeometryError::PredicateUnresolved { needed, stage },
                    ))),
                }
            })
            .transpose()?
            .ok_or(BuildError::EdgeUseSupportMismatch)?;
        for row in surface_points {
            if !points_equal(&(row[0].clone() + direction.clone()), &row[1])? {
                return Err(BuildError::EdgeUseSupportMismatch);
            }
        }

        if curve_points.len() != surface_points.len()
            || curve_weights.len() != surface_weights.len()
        {
            return Err(BuildError::EdgeUseSupportMismatch);
        }
        let weight_scale =
            (&curve_weights[0] / &surface_weights[0][0]).map_err(GeometryError::Numeric)?;
        let mut coefficients = Vec::with_capacity(curve_points.len());
        for ((curve_point, curve_weight), (surface_row, surface_row_weights)) in curve_points
            .iter()
            .zip(curve_weights)
            .zip(surface_points.iter().zip(surface_weights))
        {
            if !real_values_equal(curve_weight, &(&surface_row_weights[0] * &weight_scale))? {
                return Err(BuildError::EdgeUseSupportMismatch);
            }
            let coefficient = ((point3_component(curve_point, direction_axis)
                - point3_component(&surface_row[0], direction_axis))
                / &direction.0[direction_axis])
                .map_err(GeometryError::Numeric)?;
            if !points_equal(
                &(surface_row[0].clone() + direction.clone() * &coefficient),
                curve_point,
            )? {
                return Err(BuildError::EdgeUseSupportMismatch);
            }
            coefficients.push(coefficient);
        }
        Ok(coefficients)
    }

    /// Check a nonconstant axis-aligned UV line against a native iso curve.
    /// Both endpoints must lie on its domain. Compare the edge with the complete
    /// iso curve or its directed subcurve using the tensor image equality rules.
    pub(in crate::topology) fn validate_tensor_surface_iso_image(
        &self,
        curve: &Curve3,
        edge: &Edge,
        edge_use: &EdgeUse,
        pcurve: &Pcurve,
        surface: &Surface,
    ) -> Result<(), BuildError> {
        let line = pcurve
            .line_segment()
            .ok_or(GeometryError::UnsupportedPcurveContour)?;
        let u_constant = real_values_equal(line.start().x(), line.end().x())?;
        let v_constant = real_values_equal(line.start().y(), line.end().y())?;
        if u_constant == v_constant {
            return Err(BuildError::EdgeUseSupportMismatch);
        }
        let (axis, constant, lower, upper) = if v_constant {
            (
                SurfaceIsoAxis::U,
                line.start().y(),
                line.start().x(),
                line.end().x(),
            )
        } else {
            (
                SurfaceIsoAxis::V,
                line.start().x(),
                line.start().y(),
                line.end().y(),
            )
        };
        let complete = surface.iso_curve(axis, constant)?;
        if !complete.domain().contains_real(lower)? || !complete.domain().contains_real(upper)? {
            return Err(BuildError::EdgeUseSupportMismatch);
        }
        let (source_start, source_end) = match edge_use.direction {
            Direction::Forward => (lower, upper),
            Direction::Reversed => (upper, lower),
        };
        let segment = match decided_model_order(compare_reals(
            source_start,
            source_end,
            crate::STRICT_PREDICATES,
        ))? {
            std::cmp::Ordering::Less => complete.subcurve(source_start, source_end)?,
            std::cmp::Ordering::Greater => {
                complete.subcurve(source_end, source_start)?.reversed()?
            }
            std::cmp::Ordering::Equal => return Err(BuildError::EdgeUseSupportMismatch),
        };
        let edge_curve = curve.subcurve(
            (edge.domain.start())
                .try_real()
                .ok_or(crate::GeometryError::UnrepresentableParameter)?,
            (edge.domain.end())
                .try_real()
                .ok_or(crate::GeometryError::UnrepresentableParameter)?,
        )?;
        if !tensor_curve_images_equal(&edge_curve, &complete)?
            && !tensor_curve_images_equal(&edge_curve, &segment)?
        {
            return Err(BuildError::EdgeUseSupportMismatch);
        }
        Ok(())
    }
}

/// The graph recognizer constructs its candidate from the first column and
/// the first ruling. A common translation proves that candidate for all UV.
/// Otherwise verify the actual surface on the recognized graph. Its profile
/// coordinate is affine in the pcurve parameter. On a common knot span the
/// surface is degree one across the rulings, so clearing denominators gives
/// degree at most profile degree + pcurve degree + spatial degree in each
/// coordinate. Equality at more distinct exact parameters proves that identity.
#[allow(clippy::too_many_arguments)]
fn validate_authored_rulings(
    curve: &Curve3,
    edge_use: &EdgeUse,
    pcurve: &Pcurve,
    surface: &Surface,
    axis: SurfaceIsoAxis,
    points: &[Vec<Point3>],
    weights: &[Vec<Real>],
    profile_knots: &[Real],
) -> Result<(), BuildError> {
    if crate::geometry::linear_tensor_u_direction(points, weights)?.is_some() {
        return Ok(());
    }
    let (degree, spatial_knots) = match curve.exact_data() {
        Curve3ExactData::RationalBezier { control_points, .. } => {
            (control_points.len() - 1, Vec::new())
        }
        Curve3ExactData::Nurbs { degree, knots, .. } => (degree, knots),
        _ => return Err(BuildError::EdgeUseSupportMismatch),
    };
    let (uv_degree, uv_knots): (_, &[Real]) = match pcurve.curve().geometry() {
        Some(CurveGeometry2::RationalBezier(graph)) => (graph.degree(), &[]),
        Some(CurveGeometry2::Nurbs(graph)) => (graph.degree(), graph.knots()),
        _ => return Err(BuildError::EdgeUseSupportMismatch),
    };
    let (scale, offset) = edge_use
        .parameter_correspondence
        .affine_coefficients()
        .ok_or(BuildError::EdgeUseSupportMismatch)?;
    let start = pcurve.represented_start()?;
    let end = pcurve.represented_end()?;
    let mut cuts = Vec::new();
    insert_sorted_real(&mut cuts, start)?;
    insert_sorted_real(&mut cuts, end)?;
    let [lo, hi] = cuts.as_slice() else {
        return Err(BuildError::EdgeUseSupportMismatch);
    };
    let (lo, hi) = (lo.clone(), hi.clone());
    let mut cut = |t: &Real| -> Result<(), BuildError> {
        if decided_model_order(compare_reals(&lo, t, crate::STRICT_PREDICATES))?
            == std::cmp::Ordering::Less
            && decided_model_order(compare_reals(t, &hi, crate::STRICT_PREDICATES))?
                == std::cmp::Ordering::Less
        {
            insert_sorted_real(&mut cuts, t)?;
        }
        Ok(())
    };
    for t in uv_knots {
        cut(t)?;
    }
    for t in spatial_knots {
        cut(&((&t - offset) / scale).map_err(GeometryError::Numeric)?)?;
    }
    if !profile_knots.is_empty() {
        let (a, b) = pcurve.endpoints()?;
        let (a, b) = match axis {
            SurfaceIsoAxis::U => (a.x, b.x),
            SurfaceIsoAxis::V => (a.y, b.y),
        };
        let inverse_slope = ((end - start) / (&b - &a)).map_err(GeometryError::Numeric)?;
        for s in profile_knots {
            cut(&(start + (s - &a) * &inverse_slope))?;
        }
    }
    let count = 2 * degree as u128 + uv_degree as u128 + 1;
    let denominator = Real::from(count + 1);
    for span in cuts.windows(2) {
        // Include both knot fibers, whose ownership can differ under reversal.
        for i in 0..=count + 1 {
            let t = &span[0]
                + ((&span[1] - &span[0]) * Real::from(i) / &denominator)
                    .map_err(GeometryError::Numeric)?;
            let actual = surface.evaluate_real(&pcurve.evaluate_real(&t)?)?;
            if !points_equal(&actual, &curve.evaluate_real(&(scale * &t + offset))?)? {
                return Err(BuildError::EdgeUseSupportMismatch);
            }
        }
    }
    Ok(())
}

#[cfg(test)]
/// Authored ruling checks through the model builder’s edge-image entry point.
mod tests {
    use super::*;

    /// The weight at the lower corner initially blocks affine projection.
    /// Refining its sign must permit both traversals of the same native chart.
    #[test]
    fn native_chart_retains_the_endpoint_projection_blocker() {
        let normalize = |curve: &Curve2| {
            normalize_single_span_nurbs_pcurve(curve, &2.into(), &5.into(), &3.into(), &7.into())
        };
        for reverse in [false, true] {
            let weight = unresolved_positive_difference();
            let mut uv = vec![
                CurvePoint2::new(2.into(), 3.into()),
                CurvePoint2::new(5.into(), 7.into()),
            ];
            let mut weights = vec![weight.clone(), Real::one()];
            if reverse {
                uv.reverse();
                weights.reverse();
            }
            let source = RationalBezier2::try_new(uv, weights).unwrap();
            let failure =
                RationalBezier2::from_homogeneous_controls(source.homogeneous_controls().to_vec())
                    .unwrap_err();
            assert!(matches!(&failure, hypercurve::ExactCurveError::Blocked(b)
                if b.reason() == hypercurve::UncertaintyReason::RealSign
                    && b.operation() == hypercurve::CurveOperation2::Construction));
            let curve = Curve2::try_from(source).unwrap();
            assert_eq!(
                normalize(&curve).unwrap_err(),
                BuildError::Geometry(failure.into())
            );
            assert_eq!(
                weight.refine_sign_until(-8192),
                Some(hyperreal::RealSign::Positive)
            );
            let mapped = normalize(&curve).unwrap();
            let Some(CurveGeometry2::RationalBezier(net)) = mapped.geometry() else {
                panic!("expected the original rational family");
            };
            let (lower, upper) = if reverse {
                (net.end(), net.start())
            } else {
                (net.start(), net.end())
            };
            assert_eq!(lower, &CurvePoint2::new(0.into(), 0.into()));
            assert_eq!(upper, &CurvePoint2::new(1.into(), 1.into()));
            assert_eq!(
                net.homogeneous_controls()[usize::from(reverse)].weight(),
                &weight
            );
        }
    }

    /// The two endpoints agree after changing the second column. A Bézier
    /// or two-span NURBS edge at half width detects its changed interior,
    /// while the edge on the untouched first column still certifies.
    #[test]
    fn graph_image_checks_both_authored_columns() {
        let half = (Real::one() / Real::from(2)).unwrap();
        let quarter = &half * &half;
        for spline in [false, true] {
            let ordinates = if spline {
                vec![
                    Real::zero(),
                    quarter.clone(),
                    Real::one() - &quarter,
                    Real::one(),
                ]
            } else {
                vec![Real::zero(), half.clone(), Real::one()]
            };
            let knots = vec![
                0.into(),
                0.into(),
                0.into(),
                half.clone(),
                1.into(),
                1.into(),
                1.into(),
            ];
            let width_knots = vec![0.into(), 0.into(), 1.into(), 1.into()];
            for axis in [SurfaceIsoAxis::V, SurfaceIsoAxis::U] {
                for fraction in [Real::zero(), half.clone()] {
                    let weights = vec![Real::one(); ordinates.len()];
                    let coefficients = vec![fraction.clone(); ordinates.len()];
                    let uv = if spline {
                        materialize_nurbs_parameter_graph(2, &coefficients, &weights, &knots, axis)
                            .unwrap()
                    } else {
                        let (controls, weights) = rational_tensor_graph_controls(
                            &weights,
                            &coefficients,
                            &Real::zero(),
                            &Real::one(),
                            axis,
                        )
                        .unwrap();
                        Curve2::try_from(RationalBezier2::try_new(controls, weights).unwrap())
                            .unwrap()
                    };
                    let controls = ordinates
                        .iter()
                        .map(|y| Point3::new(fraction.clone(), y.clone(), Real::zero()))
                        .collect();
                    let curve = if spline {
                        Curve3::nurbs(2, controls, weights, knots.clone()).unwrap()
                    } else {
                        Curve3::rational_bezier(controls, weights).unwrap()
                    };
                    for (height, weight) in [(0, 1), (2, 1), (0, 2)] {
                        let mut points = Vec::new();
                        let mut weights: Vec<Vec<Real>> = Vec::new();
                        for (i, y) in ordinates.iter().enumerate() {
                            points.push(vec![
                                Point3::new(0.into(), y.clone(), 0.into()),
                                Point3::new(
                                    1.into(),
                                    y.clone(),
                                    if i == 1 { height } else { 0 }.into(),
                                ),
                            ]);
                            weights.push(vec![1.into(), if i == 1 { weight } else { 1 }.into()]);
                        }
                        if axis == SurfaceIsoAxis::U {
                            points = (0..2)
                                .map(|i| points.iter().map(|row| row[i].clone()).collect())
                                .collect();
                            weights = (0..2)
                                .map(|i| weights.iter().map(|row| row[i].clone()).collect())
                                .collect();
                        }
                        let surface = match (spline, axis) {
                            (false, _) => Surface::rational_bezier(points, weights),
                            (true, SurfaceIsoAxis::V) => Surface::nurbs(
                                1,
                                2,
                                points,
                                weights,
                                width_knots.clone(),
                                knots.clone(),
                            ),
                            (true, SurfaceIsoAxis::U) => Surface::nurbs(
                                2,
                                1,
                                points,
                                weights,
                                knots.clone(),
                                width_knots.clone(),
                            ),
                        }
                        .unwrap();
                        let valid = real_values_equal(&fraction, &Real::zero()).unwrap()
                            || (height == 0 && weight == 1);
                        let middle = Parameter::from(half.clone());
                        let actual = surface
                            .point_at(&uv.point_at(&half.clone().into()).unwrap())
                            .unwrap();
                        assert_eq!(
                            actual
                                .coincides_with(&curve.point_at(&middle).unwrap())
                                .unwrap(),
                            valid
                        );
                        let mut model = crate::ModelBuilder::new();
                        let domain = curve.domain().clone();
                        let a = model
                            .vertex(curve.point_at(domain.start()).unwrap())
                            .unwrap();
                        let b = model.vertex(curve.point_at(domain.end()).unwrap()).unwrap();
                        let c = model.curve(curve.clone()).unwrap();
                        let edge = model.edge(&a, &b, &c, domain).unwrap();
                        let p = model.pcurve(Pcurve::new(uv.clone())).unwrap();
                        let s = model.surface(surface).unwrap();
                        let result = model.validate_edge_image(
                            &edge,
                            Direction::Forward,
                            &p,
                            ParameterCorrespondence::identity(),
                            &s,
                        );
                        if valid {
                            result.unwrap();
                        } else {
                            assert_eq!(result, Err(BuildError::EdgeUseSupportMismatch));
                        }
                    }
                }
            }
        }
    }
}
