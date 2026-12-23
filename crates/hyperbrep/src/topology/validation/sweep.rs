//! Recover sweep frames and their selected domains from a closed shell.

mod chains;

use super::chart::axis_aligned_lines_tile_rectangle;
use crate::reservation::{
    collect_geometry, geometry_entry, geometry_table, insert_geometry, push_geometry,
    reserved_geometry_buffer, reserved_geometry_map, reserved_geometry_set,
};
use crate::topology::*;

impl ArenaModelBuilder {
    /// Recognize a closed sweep with planar caps and rational Bézier
    /// walls. Require represented vertices, then try grouped faces before
    /// the single-face translation proof. Other families can still qualify
    /// on `None`. Propagate missing evidence that raised a geometry error.
    ///
    /// Both proofs require positive transverse progress from a reversed
    /// lower cap and positive section orientation. This establishes the
    /// material side without replacing a curved wall by triangles.
    pub(in crate::topology) fn certified_curve_sweep_shell(
        &self,
        shell: ShellId,
    ) -> Result<Option<CertifiedCurveSweepShell>, BuildError> {
        let faces = &self.shell_ref(shell)?.faces;
        if faces.len() < 5 {
            return Ok(None);
        }
        for face_id in faces {
            let face = self.face_ref(*face_id)?;
            let kind = self.surface_ref(face.surface)?.kind();
            if !matches!(kind, SurfaceKind::Plane | SurfaceKind::RationalBezier)
                || (kind == SurfaceKind::RationalBezier && !face.inner().is_empty())
            {
                return Ok(None);
            }
            for wire in face.boundary_wires() {
                for edge_use in &self.wire_ref(*wire)?.edge_uses {
                    let edge = self.edge_ref(self.edge_use_ref(*edge_use)?.edge)?;
                    if self
                        .vertex_ref(edge.start)?
                        .point()
                        .try_coordinates()
                        .is_none()
                        || self
                            .vertex_ref(edge.end)?
                            .point()
                            .try_coordinates()
                            .is_none()
                    {
                        // Scalar sweep profiles are an optional proof, not a
                        // requirement imposed on generic planar shell validation.
                        return Ok(None);
                    }
                }
            }
        }
        if let Some(certificate) = self.certified_grouped_curve_sweep_shell(shell)? {
            return Ok(Some(certificate));
        }
        for lower in faces {
            let lower_face = self.face_ref(*lower)?;
            if lower_face.orientation != Orientation::Reversed
                || self.surface_ref(lower_face.surface)?.kind() != SurfaceKind::Plane
            {
                continue;
            }
            for upper in faces {
                let upper_face = self.face_ref(*upper)?;
                if upper_face.orientation != Orientation::Forward
                    || self.surface_ref(upper_face.surface)?.kind() != SurfaceKind::Plane
                {
                    continue;
                }
                if let Some(certificate) =
                    self.certified_curve_sweep_cap_pair(shell, *lower, *upper)?
                {
                    return Ok(Some(certificate));
                }
            }
        }
        Ok(None)
    }

    /// Try each ordered pair of distinct coplanar face groups whose
    /// members all have the required cap orientation. Stop at the first
    /// complete certificate or error. A failed match permits other pairs.
    pub(in crate::topology) fn certified_grouped_curve_sweep_shell(
        &self,
        shell: ShellId,
    ) -> Result<Option<CertifiedCurveSweepShell>, BuildError> {
        let faces = &self.shell_ref(shell)?.faces;
        let planar_groups = self.planar_face_groups(faces)?;
        for lower_group in &planar_groups {
            if lower_group
                .iter()
                .any(|index| self.faces[faces[*index].index()].orientation != Orientation::Reversed)
            {
                continue;
            }
            for upper_group in &planar_groups {
                if lower_group == upper_group
                    || upper_group.iter().any(|index| {
                        self.faces[faces[*index].index()].orientation != Orientation::Forward
                    })
                {
                    continue;
                }
                if let Some(certificate) =
                    self.certified_grouped_curve_sweep_cap_pair(faces, lower_group, upper_group)?
                {
                    return Ok(Some(certificate));
                }
            }
        }
        Ok(None)
    }

    /// Recover a common motion from corresponding cap corners. Use
    /// one path as origin and two independent offsets to solve for the
    /// moving axes. Check every other connector and the complete trimmed
    /// wall nets against this frame. Wall groups must share one longitudinal
    /// chart interval, including across splits.
    ///
    /// An affine height law permits changing axes with certified positive
    /// section area. Nonaffine progress requires fixed axes. Reverse the
    /// lower loops to recover one positive polygon and its negative holes.
    /// Corner pairing and wall matching can require quadratic searches.
    /// Borrow connector and wall nets for comparison. Decline
    /// incompatible data. Failed operations and refused axis or
    /// determinant storage propagate before any certificate is returned.
    pub(in crate::topology) fn certified_grouped_curve_sweep_cap_pair(
        &self,
        faces: &[FaceId],
        lower_group: &[usize],
        upper_group: &[usize],
    ) -> Result<Option<CertifiedCurveSweepShell>, BuildError> {
        let Some(lower_boundaries) = self.cap_boundary_use_loops(faces, lower_group)? else {
            return Ok(None);
        };
        let Some(upper_boundaries) = self.cap_boundary_use_loops(faces, upper_group)? else {
            return Ok(None);
        };
        if lower_boundaries.is_empty()
            || lower_boundaries.len() != upper_boundaries.len()
            || lower_boundaries.iter().any(|boundary| boundary.len() < 3)
            || upper_boundaries.iter().any(|boundary| boundary.len() < 3)
        {
            return Ok(None);
        }

        let lower_face = self.face_ref(faces[lower_group[0]])?;
        let upper_face = self.face_ref(faces[upper_group[0]])?;
        let SurfaceExactData::Plane {
            u: lower_u,
            v: lower_v,
            ..
        } = self.surface_ref(lower_face.surface)?.exact_data()
        else {
            return Ok(None);
        };
        let SurfaceExactData::Plane {
            u: upper_u,
            v: upper_v,
            ..
        } = self.surface_ref(upper_face.surface)?.exact_data()
        else {
            return Ok(None);
        };
        if decided_model_order(compare_reals(
            &lower_u
                .cross(&lower_v)
                .cross(&upper_u.cross(&upper_v))
                .norm_squared(),
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != std::cmp::Ordering::Equal
        {
            return Ok(None);
        }

        let lower_vertices = self.boundary_loop_vertex_set(&lower_boundaries)?;
        let upper_vertices = self.boundary_loop_vertex_set(&upper_boundaries)?;
        if !lower_vertices.is_disjoint(&upper_vertices) {
            return Ok(None);
        }
        let mut face_set = reserved_geometry_set(faces.len())?;
        face_set.extend(faces.iter().copied());
        let chains =
            self.complete_tensor_path_chains(faces, &face_set, &lower_vertices, &upper_vertices)?;
        let count = chains.len();
        let mut targets = reserved_geometry_set(count)?;
        let mut connector_by_lower = reserved_geometry_map(count)?;
        let mut path_parameter_bounds = None;
        for chain in chains {
            if let Some((start, end)) = &path_parameter_bounds {
                if !real_values_equal(start, &chain.parameter_start)?
                    || !real_values_equal(end, &chain.parameter_end)?
                {
                    return Ok(None);
                }
            } else {
                path_parameter_bounds =
                    Some((chain.parameter_start.clone(), chain.parameter_end.clone()));
            }
            targets.insert(chain.upper);
            if connector_by_lower
                .insert(chain.lower, chain.curve)
                .is_some()
            {
                return Ok(None);
            }
        }
        let Some((path_parameter_start, path_parameter_end)) = path_parameter_bounds else {
            return Ok(None);
        };
        if count < 3 || targets.len() != count {
            return Ok(None);
        }

        let reference = *connector_by_lower
            .keys()
            .min()
            .expect("grouped curve sweep has connectors");
        let reference_point = self.vertex_ref(reference)?.represented_point()?.clone();
        let path = connector_by_lower[&reference].clone();
        if !real_values_equal(path.domain().represented_start()?, &Real::zero())?
            || !real_values_equal(path.domain().represented_end()?, &Real::one())?
        {
            return Ok(None);
        }
        let net = path
            .rational_bezier_geometry()
            .expect("connector kind was checked");
        let path_controls = net.control_points;
        let path_weights = net.weights;
        let Some(progress) =
            certified_sweep_progress(path_controls, path_weights, &lower_u.cross(&lower_v))?
        else {
            return Ok(None);
        };
        let mut lower_coordinates = reserved_geometry_map(count)?;
        let mut connector_controls = reserved_geometry_map(count)?;
        let mut sorted_lower = geometry_table(connector_by_lower.keys().copied())?;
        sorted_lower.sort_unstable();
        for lower in &sorted_lower {
            lower_coordinates.insert(
                *lower,
                project_point_to_plane_frame(
                    self.vertex_ref(*lower)?.represented_point()?,
                    &reference_point,
                    &lower_u,
                    &lower_v,
                )?,
            );
            let net = connector_by_lower[lower]
                .rational_bezier_geometry()
                .expect("connector kind was checked");
            let control_points = net.control_points;
            let weights = net.weights;
            if control_points.len() != path_controls.len()
                || !rational_bezier_weights_proportional(weights, path_weights)?
            {
                return Ok(None);
            }
            connector_controls.insert(*lower, control_points);
        }

        let mut basis = None;
        for first in &sorted_lower {
            let first_coordinate = &lower_coordinates[first];
            for second in &sorted_lower {
                let second_coordinate = &lower_coordinates[second];
                let determinant = first_coordinate.x() * second_coordinate.y()
                    - first_coordinate.y() * second_coordinate.x();
                if decided_model_order(compare_reals(
                    &determinant,
                    &Real::zero(),
                    crate::STRICT_PREDICATES,
                ))? != std::cmp::Ordering::Equal
                {
                    basis = Some((*first, *second, determinant));
                    break;
                }
            }
            if basis.is_some() {
                break;
            }
        }
        let Some((first_basis, second_basis, basis_determinant)) = basis else {
            return Ok(None);
        };
        let first_coordinate = &lower_coordinates[&first_basis];
        let second_coordinate = &lower_coordinates[&second_basis];
        let first_controls = &connector_controls[&first_basis];
        let second_controls = &connector_controls[&second_basis];
        let mut u_controls = reserved_geometry_buffer(path_controls.len())?;
        let mut v_controls = reserved_geometry_buffer(path_controls.len())?;
        for index in 0..path_controls.len() {
            let first_difference = &first_controls[index] - &path_controls[index];
            let second_difference = &second_controls[index] - &path_controls[index];
            u_controls.push(divide_vector_by_real(
                first_difference.clone() * second_coordinate.y()
                    - second_difference.clone() * first_coordinate.y(),
                &basis_determinant,
            )?);
            v_controls.push(divide_vector_by_real(
                second_difference * first_coordinate.x() - first_difference * second_coordinate.x(),
                &basis_determinant,
            )?);
        }
        if progress == SweepProgress::Monotone {
            // Non-affine progress is inverted through one plane contact of the
            // path; the section frame must then be the same at every parameter.
            for (u, v) in u_controls.iter().zip(&v_controls) {
                if !vectors_equal(u, &u_controls[0])? || !vectors_equal(v, &v_controls[0])? {
                    return Ok(None);
                }
            }
        }
        let Some(area_scale_integral) = certified_sweep_frame_area_integral(
            &u_controls,
            &v_controls,
            path_weights,
            &lower_u.cross(&lower_v),
        )?
        else {
            return Ok(None);
        };
        for lower in &sorted_lower {
            let coordinate = &lower_coordinates[lower];
            for (index, actual) in connector_controls[lower].iter().enumerate() {
                let expected = path_controls[index].clone()
                    + u_controls[index].clone() * coordinate.x()
                    + v_controls[index].clone() * coordinate.y();
                if !points_equal(actual, &expected)? {
                    return Ok(None);
                }
            }
        }

        let ordered_boundaries = collect_geometry(lower_boundaries.iter().map(|boundary| {
            let mut ordered = collect_geometry(
                boundary
                    .iter()
                    .map(|edge_use| self.directed_vertices(*edge_use).map(|vertices| vertices.0)),
            )?;
            ordered.reverse();
            Ok::<_, BuildError>(ordered)
        }))?;
        let mut seen = reserved_geometry_set(count)?;
        let mut ordered_corner_boundaries = reserved_geometry_buffer(ordered_boundaries.len())?;
        for boundary in &ordered_boundaries {
            let mut corners = Vec::new();
            for &vertex in boundary {
                if connector_by_lower.contains_key(&vertex) {
                    if !seen.insert(vertex) {
                        return Ok(None);
                    }
                    push_geometry(&mut corners, vertex)?;
                }
            }
            if corners.len() < 3 {
                return Ok(None);
            }
            ordered_corner_boundaries.push(corners);
        }
        if seen.len() != count {
            return Ok(None);
        }

        let mut cap_indices = HashSet::new();
        for &index in lower_group.iter().chain(upper_group) {
            insert_geometry(&mut cap_indices, index)?;
        }
        let mut side_groups = HashMap::<SurfaceId, Vec<usize>>::new();
        for (index, face_id) in faces.iter().enumerate() {
            if cap_indices.contains(&index) {
                continue;
            }
            let face = self.face_ref(*face_id)?;
            if face.orientation != Orientation::Forward
                || self.surface_ref(face.surface)?.kind() != SurfaceKind::RationalBezier
            {
                return Ok(None);
            }
            push_geometry(
                geometry_entry(&mut side_groups, face.surface)?.or_default(),
                index,
            )?;
        }
        if side_groups.len() != count {
            return Ok(None);
        }
        let mut represented_surfaces = reserved_geometry_set(count)?;
        for ordered_corners in &ordered_corner_boundaries {
            for index in 0..ordered_corners.len() {
                let start = ordered_corners[index];
                let end = ordered_corners[(index + 1) % ordered_corners.len()];
                let start_coordinate = &lower_coordinates[&start];
                let end_coordinate = &lower_coordinates[&end];
                let mut matching = None;
                for (surface_id, group) in &side_groups {
                    let restricted_surface = self.restricted_curve_sweep_side_surface(
                        *surface_id,
                        &path_parameter_start,
                        &path_parameter_end,
                    )?;
                    let wall = restricted_surface
                        .bezier_surface_net()
                        .expect("side surface kind was checked");
                    if framed_rational_bezier_surface_equal(
                        wall.controls,
                        wall.weights,
                        RationalBezierSweepControlView {
                            path_points: path_controls,
                            path_weights,
                            u_controls: &u_controls,
                            v_controls: &v_controls,
                        },
                        start_coordinate,
                        end_coordinate,
                    )? && matching.replace((*surface_id, group)).is_some()
                    {
                        return Ok(None);
                    }
                }
                let Some((surface_id, group)) = matching else {
                    return Ok(None);
                };
                if !represented_surfaces.insert(surface_id)
                    || !self.certifies_tensor_face_group(
                        faces,
                        group,
                        &Real::zero(),
                        &Real::one(),
                        &path_parameter_start,
                        &path_parameter_end,
                    )?
                {
                    return Ok(None);
                }
            }
        }
        if represented_surfaces.len() != side_groups.len() {
            return Ok(None);
        }

        let contours = collect_geometry(ordered_boundaries.iter().map(|boundary| {
            let points = collect_geometry(boundary.iter().map(|vertex| {
                project_point_to_plane_frame(
                    self.vertex_ref(*vertex)?.represented_point()?,
                    &reference_point,
                    &lower_u,
                    &lower_v,
                )
            }))?;
            super::polygon_contour(&points)
        }))?;
        let mut profile = None;
        let mut holes = Vec::new();
        for contour in contours {
            let area = contour.signed_area().map_err(GeometryError::from)?.ok_or(
                BuildError::DegenerateShellVolume(
                    self.face_shell[faces[0].index()].expect("shell faces are assigned"),
                ),
            )?;
            match decided_model_order(compare_reals(
                &area,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? {
                std::cmp::Ordering::Greater => {
                    if profile.replace(contour).is_some() {
                        return Ok(None);
                    }
                }
                std::cmp::Ordering::Less => push_geometry(&mut holes, contour)?,
                std::cmp::Ordering::Equal => return Ok(None),
            }
        }
        let Some(profile) = profile else {
            return Ok(None);
        };
        Ok(Some(CertifiedCurveSweepShell {
            profile,
            holes,
            u_path: vector_control_curve(u_controls, path_weights)?,
            v_path: vector_control_curve(v_controls, path_weights)?,
            path,
            area_scale_integral,
            progress,
        }))
    }

    /// Select the wall at longitudinal coordinates `[start, end]` inside
    /// the unit domain. Split at the upper end first, then at `start/end`
    /// in the retained chart. The full range keeps the original surface.
    /// Reject an empty or out-of-bounds range and propagate split failures.
    pub(in crate::topology) fn restricted_curve_sweep_side_surface(
        &self,
        surface: SurfaceId,
        start: &Real,
        end: &Real,
    ) -> Result<Surface, BuildError> {
        let source = self.surface_ref(surface)?.clone();
        if real_values_equal(start, &Real::zero())? && real_values_equal(end, &Real::one())? {
            return Ok(source);
        }
        if decided_model_order(compare_reals(
            start,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? == std::cmp::Ordering::Less
            || decided_model_order(compare_reals(end, &Real::one(), crate::STRICT_PREDICATES))?
                == std::cmp::Ordering::Greater
            || decided_model_order(compare_reals(start, end, crate::STRICT_PREDICATES))?
                != std::cmp::Ordering::Less
        {
            return Err(GeometryError::InvalidParameterDomain.into());
        }
        let selected =
            if decided_model_order(compare_reals(end, &Real::one(), crate::STRICT_PREDICATES))?
                == std::cmp::Ordering::Less
            {
                source.split_v_at(end)?.0
            } else {
                source
            };
        if decided_model_order(compare_reals(
            start,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? == std::cmp::Ordering::Equal
        {
            return Ok(selected);
        }
        let relative = (start / end).map_err(GeometryError::Numeric)?;
        Ok(selected.split_v_at(&relative)?.1)
    }

    /// Cancel internal uses of a common wall and require a single
    /// boundary of straight pcurves. Partition the nonzero segments among
    /// the four requested sides and prove each is tiled exactly. A gap,
    /// branch, off-side segment or extra loop defeats this proof.
    pub(in crate::topology) fn certifies_tensor_face_group(
        &self,
        faces: &[FaceId],
        group: &[usize],
        u_start: &Real,
        u_end: &Real,
        v_start: &Real,
        v_end: &Real,
    ) -> Result<bool, BuildError> {
        let Some(boundaries) = self.cap_boundary_use_loops(faces, group)? else {
            return Ok(false);
        };
        if boundaries.len() != 1 {
            return Ok(false);
        }
        axis_aligned_lines_tile_rectangle(
            boundaries[0].iter().map(|id| {
                let edge_use = self.edge_use_ref(*id)?;
                Ok(self.pcurve_ref(edge_use.pcurve)?.line_segment())
            }),
            u_start,
            u_end,
            v_start,
            v_end,
        )
    }

    /// Recognize a fixed frame with one simple polygon per cap and one
    /// complete translated tensor per edge. Verify the vertex bijection,
    /// each connector's full domain and proportional weights, positive
    /// plane progress, and each wall's control net. This fallback cannot
    /// use an untrimmed source to stand in for a shorter edge. Return
    /// `None` on incompatibility and propagate exact validation errors.
    pub(in crate::topology) fn certified_curve_sweep_cap_pair(
        &self,
        shell: ShellId,
        lower_face_id: FaceId,
        upper_face_id: FaceId,
    ) -> Result<Option<CertifiedCurveSweepShell>, BuildError> {
        if lower_face_id == upper_face_id {
            return Ok(None);
        }
        let lower_face = self.face_ref(lower_face_id)?;
        let upper_face = self.face_ref(upper_face_id)?;
        let (Some(lower_wire_id), Some(upper_wire_id)) = (lower_face.outer(), upper_face.outer())
        else {
            return Ok(None);
        };
        let lower_wire = self.wire_ref(lower_wire_id)?;
        let upper_wire = self.wire_ref(upper_wire_id)?;
        let count = lower_wire.edge_uses.len();
        if count < 3 || upper_wire.edge_uses.len() != count {
            return Ok(None);
        }
        let SurfaceExactData::Plane {
            u: lower_u,
            v: lower_v,
            ..
        } = self.surface_ref(lower_face.surface)?.exact_data()
        else {
            return Ok(None);
        };
        let SurfaceExactData::Plane {
            u: upper_u,
            v: upper_v,
            ..
        } = self.surface_ref(upper_face.surface)?.exact_data()
        else {
            return Ok(None);
        };
        if decided_model_order(compare_reals(
            &lower_u
                .cross(&lower_v)
                .cross(&upper_u.cross(&upper_v))
                .norm_squared(),
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != std::cmp::Ordering::Equal
        {
            return Ok(None);
        }

        let lower_vertices = self.wire_vertex_set(lower_wire_id)?;
        let upper_vertices = self.wire_vertex_set(upper_wire_id)?;
        if lower_vertices.len() != count
            || upper_vertices.len() != count
            || !lower_vertices.is_disjoint(&upper_vertices)
        {
            return Ok(None);
        }
        let lower_edges = self.wire_edge_set(lower_wire_id)?;
        let upper_edges = self.wire_edge_set(upper_wire_id)?;
        if lower_edges.iter().any(|edge_id| {
            self.curves[self.edges[edge_id.index()].curve.index()].kind() != Curve3Kind::Line
        }) || upper_edges.iter().any(|edge_id| {
            self.curves[self.edges[edge_id.index()].curve.index()].kind() != Curve3Kind::Line
        }) {
            return Ok(None);
        }
        let shell_edges = self.shell_edge_set(&self.shell_ref(shell)?.faces)?;
        let mut cross_edges = HashSet::new();
        for &id in &shell_edges {
            let edge = &self.edges[id.index()];
            if (lower_vertices.contains(&edge.start) && upper_vertices.contains(&edge.end))
                || (lower_vertices.contains(&edge.end) && upper_vertices.contains(&edge.start))
            {
                insert_geometry(&mut cross_edges, id)?;
            }
        }
        if cross_edges.len() != count
            || shell_edges.len() != count * 3
            || self.shell_ref(shell)?.faces.len() != count + 2
        {
            return Ok(None);
        }

        let mut correspondence = reserved_geometry_map(count)?;
        let mut connector_by_lower = reserved_geometry_map(count)?;
        for edge_id in &cross_edges {
            let edge = self.edge_ref(*edge_id)?;
            let (lower, upper, curve) = if lower_vertices.contains(&edge.start) {
                (edge.start, edge.end, self.curve_ref(edge.curve)?.clone())
            } else {
                (
                    edge.end,
                    edge.start,
                    self.curve_ref(edge.curve)?.reversed()?,
                )
            };
            // This fallback compares entire carrier nets. Only the grouped
            // proof can certify a trim by restricting its wall and path.
            if curve.kind() != Curve3Kind::RationalBezier
                || !real_values_equal(
                    edge.domain.represented_start()?,
                    curve.domain().represented_start()?,
                )?
                || !real_values_equal(
                    edge.domain.represented_end()?,
                    curve.domain().represented_end()?,
                )?
                || correspondence.insert(lower, upper).is_some()
                || connector_by_lower.insert(lower, curve).is_some()
            {
                return Ok(None);
            }
        }
        let mut targets = reserved_geometry_set(count)?;
        targets.extend(correspondence.values().copied());
        if correspondence.len() != count || targets.len() != count {
            return Ok(None);
        }
        for lower_edge_id in &lower_edges {
            let lower_edge = self.edge_ref(*lower_edge_id)?;
            let mapped_start = correspondence[&lower_edge.start];
            let mapped_end = correspondence[&lower_edge.end];
            if !upper_edges.iter().any(|upper_edge_id| {
                let upper_edge = &self.edges[upper_edge_id.index()];
                (upper_edge.start == mapped_start && upper_edge.end == mapped_end)
                    || (upper_edge.start == mapped_end && upper_edge.end == mapped_start)
            }) {
                return Ok(None);
            }
        }

        let reference = *lower_vertices
            .iter()
            .min()
            .expect("curve sweep cap has vertices");
        let reference_point = self.vertex_ref(reference)?.represented_point()?.clone();
        let path = connector_by_lower[&reference].clone();
        if !real_values_equal(path.domain().represented_start()?, &Real::zero())?
            || !real_values_equal(path.domain().represented_end()?, &Real::one())?
        {
            return Ok(None);
        }
        let net = path
            .rational_bezier_geometry()
            .expect("connector kind was checked");
        let path_controls = net.control_points;
        let path_weights = net.weights;
        let Some(progress) =
            certified_sweep_progress(path_controls, path_weights, &lower_u.cross(&lower_v))?
        else {
            return Ok(None);
        };
        for lower in &lower_vertices {
            let offset = self.vertex_ref(*lower)?.represented_point()? - &reference_point;
            let net = connector_by_lower[lower]
                .rational_bezier_geometry()
                .expect("connector kind was checked");
            let control_points = net.control_points;
            let weights = net.weights;
            if !translated_rational_bezier_data_equal(
                control_points,
                weights,
                path_controls,
                path_weights,
                &offset,
            )? {
                return Ok(None);
            }
        }

        let mut represented_lower_edges = reserved_geometry_set(count)?;
        for face_id in &self.shell_ref(shell)?.faces {
            if *face_id == lower_face_id || *face_id == upper_face_id {
                continue;
            }
            let face = self.face_ref(*face_id)?;
            if face.orientation != Orientation::Forward
                || self.surface_ref(face.surface)?.kind() != SurfaceKind::RationalBezier
            {
                return Ok(None);
            }
            let Some(wire_id) = face.outer() else {
                return Ok(None);
            };
            let edges = self.wire_edge_set(wire_id)?;
            let mut lower_hits = edges.intersection(&lower_edges);
            let mut upper_hits = edges.intersection(&upper_edges);
            let cross_hits = edges.intersection(&cross_edges);
            let (Some(&lower), Some(&upper)) = (lower_hits.next(), upper_hits.next()) else {
                return Ok(None);
            };
            if edges.len() != 4
                || lower_hits.next().is_some()
                || upper_hits.next().is_some()
                || cross_hits.clone().count() != 2
                || !represented_lower_edges.insert(lower)
            {
                return Ok(None);
            }
            let lower_edge = self.edge_ref(lower)?;
            let mapped_start = correspondence[&lower_edge.start];
            let mapped_end = correspondence[&lower_edge.end];
            let upper_edge = self.edge_ref(upper)?;
            if !((upper_edge.start == mapped_start && upper_edge.end == mapped_end)
                || (upper_edge.start == mapped_end && upper_edge.end == mapped_start))
            {
                return Ok(None);
            }
            for (lower, upper) in [
                (lower_edge.start, mapped_start),
                (lower_edge.end, mapped_end),
            ] {
                if !cross_hits.clone().any(|edge_id| {
                    let edge = &self.edges[edge_id.index()];
                    (edge.start == lower && edge.end == upper)
                        || (edge.start == upper && edge.end == lower)
                }) {
                    return Ok(None);
                }
            }
            let start_offset =
                self.vertex_ref(lower_edge.start)?.represented_point()? - &reference_point;
            let end_offset =
                self.vertex_ref(lower_edge.end)?.represented_point()? - &reference_point;
            let wall = self
                .surface_ref(face.surface)?
                .bezier_surface_net()
                .expect("side surface kind was checked");
            if !translated_rational_bezier_surface_equal(
                wall.controls,
                wall.weights,
                path_controls,
                path_weights,
                &start_offset,
                &end_offset,
            )? {
                return Ok(None);
            }
        }
        if represented_lower_edges != lower_edges {
            return Ok(None);
        }

        let mut ordered = collect_geometry(
            lower_wire
                .edge_uses
                .iter()
                .map(|use_id| self.directed_vertices(*use_id).map(|vertices| vertices.0)),
        )?;
        ordered.reverse();
        let reference_position = ordered
            .iter()
            .position(|vertex| *vertex == reference)
            .expect("lower cap order contains every vertex");
        ordered.rotate_left(reference_position);
        let profile_points = collect_geometry(ordered.iter().map(|vertex| {
            project_point_to_plane_frame(
                self.vertex_ref(*vertex)?.represented_point()?,
                &reference_point,
                &lower_u,
                &lower_v,
            )
        }))?;
        let profile = super::polygon_contour(&profile_points)?;
        let area = profile
            .signed_area()
            .map_err(GeometryError::from)?
            .ok_or(BuildError::DegenerateShellVolume(shell))?;
        if decided_model_order(compare_reals(
            &area,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != std::cmp::Ordering::Greater
        {
            return Ok(None);
        }
        Ok(Some(CertifiedCurveSweepShell {
            profile,
            holes: Vec::new(),
            u_path: constant_vector_curve(&lower_u, path_weights)?,
            v_path: constant_vector_curve(&lower_v, path_weights)?,
            path,
            area_scale_integral: Real::one(),
            progress,
        }))
    }
}
