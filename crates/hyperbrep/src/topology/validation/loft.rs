//! Recover corresponding polygon sections from a staged shell.

use crate::reservation::{
    collect_geometry, copy_slice, geometry_table, geometry_vec, insert_geometry, push_geometry,
    reserve_geometry_slot, reserved_geometry_buffer, reserved_geometry_map, reserved_geometry_set,
};
use crate::topology::*;

/// Precompute the Gram matrix for one admitted plane basis. Project
/// each section relative to its moving origin, retaining shear and
/// nonunit scale. Propagate any failure to divide by the determinant.
fn loft_projection<'a>(
    lower_u: &'a Vector3,
    lower_v: &'a Vector3,
) -> impl Fn(&Point3, &Point3) -> Result<CurvePoint2, BuildError> + 'a {
    let uu = lower_u.dot(lower_u);
    let uv = lower_u.dot(lower_v);
    let vv = lower_v.dot(lower_v);
    let determinant = &uu * &vv - &uv * &uv;
    move |point: &Point3, origin: &Point3| -> Result<CurvePoint2, BuildError> {
        let displacement = point - origin;
        let du = displacement.dot(lower_u);
        let dv = displacement.dot(lower_v);
        Ok(CurvePoint2::new(
            ((&du * &vv - &dv * &uv) / &determinant).map_err(GeometryError::Numeric)?,
            ((&dv * &uu - &du * &uv) / &determinant).map_err(GeometryError::Numeric)?,
        ))
    }
}

/// Close a projected ring in its certified cyclic order. A segment
/// failure aborts the proof before checking the signed area.
fn loft_contour(points: &[CurvePoint2]) -> Result<Contour2, BuildError> {
    let segments = collect_geometry((0..points.len()).map(|index| {
        LineSeg2::try_new(
            points[index].clone(),
            points[(index + 1) % points.len()].clone(),
        )
        .map(Segment2::Line)
        .map_err(GeometryError::from)
    }))?;
    Ok(Contour2::try_new(segments).map_err(GeometryError::from)?)
}

impl ArenaModelBuilder {
    /// Seek a pair of oppositely oriented cap charts among hole-free
    /// planes and rational Bézier faces with straight edges. This proof
    /// needs scalar vertices for the section coordinates. Other shell
    /// proofs can still apply when no pair qualifies. A failed predicate
    /// propagates instead of excluding a candidate by tolerance.
    ///
    /// The caller must check the signed frame determinant before admitting
    /// the exterior. Recognition alone does not establish outward winding.
    pub(in crate::topology) fn certified_loft_shell(
        &self,
        shell: ShellId,
    ) -> Result<Option<CertifiedLoftShell>, BuildError> {
        let faces = &self.shell_ref(shell)?.faces;
        if faces.len() < 5 {
            return Ok(None);
        }
        for face_id in faces {
            let face = self.face_ref(*face_id)?;
            if !matches!(
                self.surface_ref(face.surface)?.kind(),
                SurfaceKind::Plane | SurfaceKind::RationalBezier
            ) || !face.inner().is_empty()
            {
                return Ok(None);
            }
            for wire_id in face.boundary_wires() {
                for use_id in &self.wire_ref(*wire_id)?.edge_uses {
                    let edge = self.edge_ref(self.edge_use_ref(*use_id)?.edge)?;
                    if self.curve_ref(edge.curve)?.kind() != Curve3Kind::Line
                        || self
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
                        // This optional loft proof constructs scalar section profiles.
                        // Other shell proofs may admit retained selected vertices.
                        return Ok(None);
                    }
                }
            }
        }
        for lower in faces {
            if self.face_ref(*lower)?.orientation != Orientation::Reversed {
                continue;
            }
            for upper in faces {
                if self.face_ref(*upper)?.orientation != Orientation::Forward {
                    continue;
                }
                if let Some(certificate) = self.certified_loft_cap_pair(shell, *lower, *upper)? {
                    return Ok(Some(certificate));
                }
            }
        }
        Ok(None)
    }

    /// Try a single span first. If the topology or interpolation fails
    /// that sufficient test, look for intermediate rings between the same
    /// reversed lower and forward upper faces. Propagate validation errors.
    pub(in crate::topology) fn certified_loft_cap_pair(
        &self,
        shell: ShellId,
        lower_face_id: FaceId,
        upper_face_id: FaceId,
    ) -> Result<Option<CertifiedLoftShell>, BuildError> {
        if let Some(certificate) =
            self.certified_two_section_loft_cap_pair(shell, lower_face_id, upper_face_id)?
        {
            return Ok(Some(certificate));
        }
        self.certified_multi_section_loft_cap_pair(shell, lower_face_id, upper_face_id)
    }

    /// Recover at least three parallel rings by strict ordering of
    /// normalized heights. Require a bijection across each adjacent pair,
    /// cyclic edge correspondence, and one quadrilateral wall per lower
    /// edge. No connector can skip an intermediate seam.
    ///
    /// Project each ring relative to a common moving origin. Keep a
    /// positive homothety or a certified convex interpolation per span.
    /// Weight each integrated area by its fraction of the total height.
    /// Inserting vertices into ordered layers can take quadratic work.
    /// A missing structural proof returns `None`. Indeterminate geometry
    /// and arithmetic failures propagate.
    pub(in crate::topology) fn certified_multi_section_loft_cap_pair(
        &self,
        shell: ShellId,
        lower_face_id: FaceId,
        upper_face_id: FaceId,
    ) -> Result<Option<CertifiedLoftShell>, BuildError> {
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
        let Some((lower_u, lower_v)) = self.surface_ref(lower_face.surface)?.plane_directions()
        else {
            return Ok(None);
        };
        let Some((upper_u, upper_v)) = self.surface_ref(upper_face.surface)?.plane_directions()
        else {
            return Ok(None);
        };
        if decided_model_order(compare_reals(
            &lower_u
                .cross(lower_v)
                .cross(&upper_u.cross(upper_v))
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
        let shell_edges = self.shell_edge_set(&self.shell_ref(shell)?.faces)?;
        let shell_vertices = self.shell_vertex_set(shell)?;
        let reference = *lower_vertices.iter().min().expect("loft cap has vertices");
        let reference_point = self.vertex_ref(reference)?.represented_point()?.clone();
        let upper_height_reference =
            self.vertex_ref(*upper_vertices.iter().min().expect("loft cap has vertices"))?;
        let normal = lower_u.cross(lower_v);
        let height_denominator =
            normal.dot(&(upper_height_reference.represented_point()? - &reference_point));
        if decided_model_order(compare_reals(
            &height_denominator,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? == std::cmp::Ordering::Equal
        {
            return Ok(None);
        }

        let mut sorted_vertices = geometry_table(shell_vertices.iter().copied())?;
        sorted_vertices.sort_unstable_by_key(|vertex| vertex.index());
        let mut layers = Vec::<(Real, Vec<VertexId>)>::new();
        for vertex in sorted_vertices {
            let height = (normal
                .dot(&(self.vertex_ref(vertex)?.represented_point()? - &reference_point))
                / &height_denominator)
                .map_err(GeometryError::Numeric)?;
            if decided_model_order(compare_reals(
                &height,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == std::cmp::Ordering::Less
                || decided_model_order(compare_reals(
                    &height,
                    &Real::one(),
                    crate::STRICT_PREDICATES,
                ))? == std::cmp::Ordering::Greater
            {
                return Ok(None);
            }
            let mut inserted = false;
            for index in 0..layers.len() {
                match decided_model_order(compare_reals(
                    &height,
                    &layers[index].0,
                    crate::STRICT_PREDICATES,
                ))? {
                    std::cmp::Ordering::Equal => {
                        push_geometry(&mut layers[index].1, vertex)?;
                        inserted = true;
                        break;
                    }
                    std::cmp::Ordering::Less => {
                        reserve_geometry_slot(&mut layers)?;
                        layers.insert(index, (height.clone(), geometry_vec([vertex])?));
                        inserted = true;
                        break;
                    }
                    std::cmp::Ordering::Greater => {}
                }
            }
            if !inserted {
                push_geometry(&mut layers, (height, geometry_vec([vertex])?))?;
            }
        }
        if layers.len() < 3
            || layers.iter().any(|(_, vertices)| vertices.len() != count)
            || decided_model_order(compare_reals(
                &layers[0].0,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? != std::cmp::Ordering::Equal
            || decided_model_order(compare_reals(
                &layers.last().expect("loft has layers").0,
                &Real::one(),
                crate::STRICT_PREDICATES,
            ))? != std::cmp::Ordering::Equal
        {
            return Ok(None);
        }

        let mut vertex_layer = reserved_geometry_map(shell_vertices.len())?;
        for (layer, (_, vertices)) in layers.iter().enumerate() {
            for vertex in vertices {
                vertex_layer.insert(*vertex, layer);
            }
        }
        let mut ring_edges = geometry_table((0..layers.len()).map(|_| HashSet::new()))?;
        let mut connector_edges = geometry_table((1..layers.len()).map(|_| HashSet::new()))?;
        for edge_id in &shell_edges {
            let edge = self.edge_ref(*edge_id)?;
            let first = vertex_layer[&edge.start];
            let second = vertex_layer[&edge.end];
            if first == second {
                insert_geometry(&mut ring_edges[first], *edge_id)?;
            } else if first.abs_diff(second) == 1 {
                insert_geometry(&mut connector_edges[first.min(second)], *edge_id)?;
            } else {
                return Ok(None);
            }
        }
        if ring_edges.iter().any(|edges| edges.len() != count)
            || connector_edges.iter().any(|edges| edges.len() != count)
            || ring_edges[0] != lower_edges
            || ring_edges[ring_edges.len() - 1] != upper_edges
            || self.shell_ref(shell)?.faces.len() != 2 + count * (layers.len() - 1)
        {
            return Ok(None);
        }

        let mut first_order = collect_geometry(
            lower_wire
                .edge_uses
                .iter()
                .map(|use_id| self.directed_vertices(*use_id).map(|vertices| vertices.0)),
        )?;
        first_order.reverse();
        let reference_position = first_order
            .iter()
            .position(|vertex| *vertex == reference)
            .expect("lower cap order contains every lower vertex");
        first_order.rotate_left(reference_position);
        let mut ordered_layers = reserved_geometry_buffer(layers.len())?;
        ordered_layers.push(first_order);
        let mut correspondences = reserved_geometry_buffer(layers.len() - 1)?;
        for span in 0..layers.len() - 1 {
            let mut correspondence = reserved_geometry_map(count)?;
            for edge_id in &connector_edges[span] {
                let edge = self.edge_ref(*edge_id)?;
                let (lower, upper) = if vertex_layer[&edge.start] == span {
                    (edge.start, edge.end)
                } else {
                    (edge.end, edge.start)
                };
                if vertex_layer[&upper] != span + 1 || correspondence.insert(lower, upper).is_some()
                {
                    return Ok(None);
                }
            }
            // Each connector joins adjacent layers. Requiring one image
            // for every ordered source and distinct images covers the
            // next layer, whose cardinality is already known.
            let mut next_order = reserved_geometry_buffer(count)?;
            let mut images = reserved_geometry_set(count)?;
            for vertex in &ordered_layers[span] {
                let Some(&image) = correspondence.get(vertex) else {
                    return Ok(None);
                };
                if !images.insert(image) {
                    return Ok(None);
                }
                next_order.push(image);
            }
            for index in 0..count {
                let first = next_order[index];
                let second = next_order[(index + 1) % count];
                if !ring_edges[span + 1].iter().any(|edge_id| {
                    let edge = &self.edges[edge_id.index()];
                    (edge.start == first && edge.end == second)
                        || (edge.start == second && edge.end == first)
                }) {
                    return Ok(None);
                }
            }
            ordered_layers.push(next_order);
            correspondences.push(correspondence);
        }
        if !ordered_layers
            .last()
            .expect("loft has an upper layer")
            .iter()
            .all(|v| upper_vertices.contains(v))
        {
            return Ok(None);
        }

        let mut represented_lower_edges =
            geometry_table((1..layers.len()).map(|_| HashSet::new()))?;
        for face_id in &self.shell_ref(shell)?.faces {
            if *face_id == lower_face_id || *face_id == upper_face_id {
                continue;
            }
            let face = self.face_ref(*face_id)?;
            let Some(wire) = face.outer() else {
                return Ok(None);
            };
            let edges = self.wire_edge_set(wire)?;
            if edges.len() != 4 {
                return Ok(None);
            }
            // Four distinct edges leave room for exactly two ring edges
            // and two connectors. Search rings in ascending layer order.
            let mut rings = ring_edges.iter().enumerate().flat_map(|(layer, ring)| {
                edges
                    .intersection(ring)
                    .copied()
                    .map(move |edge| (layer, edge))
            });
            let (Some((span, lower_edge_id)), Some((next, upper_edge_id)), None) =
                (rings.next(), rings.next(), rings.next())
            else {
                return Ok(None);
            };
            if next != span + 1 {
                return Ok(None);
            }
            let mut connectors = edges.intersection(&connector_edges[span]).copied();
            let (Some(a), Some(b), None) =
                (connectors.next(), connectors.next(), connectors.next())
            else {
                return Ok(None);
            };
            if !insert_geometry(&mut represented_lower_edges[span], lower_edge_id)? {
                return Ok(None);
            }
            let lower_edge = self.edge_ref(lower_edge_id)?;
            let mapped_start = correspondences[span][&lower_edge.start];
            let mapped_end = correspondences[span][&lower_edge.end];
            let upper_edge = self.edge_ref(upper_edge_id)?;
            if !((upper_edge.start == mapped_start && upper_edge.end == mapped_end)
                || (upper_edge.start == mapped_end && upper_edge.end == mapped_start))
            {
                return Ok(None);
            }
            for (lower, upper) in [
                (lower_edge.start, mapped_start),
                (lower_edge.end, mapped_end),
            ] {
                if ![a, b].into_iter().any(|edge_id| {
                    let edge = &self.edges[edge_id.index()];
                    (edge.start == lower && edge.end == upper)
                        || (edge.start == upper && edge.end == lower)
                }) {
                    return Ok(None);
                }
            }
            match self.surface_ref(face.surface)?.kind() {
                SurfaceKind::Plane => {}
                SurfaceKind::RationalBezier => {
                    let expected = [
                        self.vertex_ref(lower_edge.start)?.represented_point()?,
                        self.vertex_ref(lower_edge.end)?.represented_point()?,
                        self.vertex_ref(mapped_start)?.represented_point()?,
                        self.vertex_ref(mapped_end)?.represented_point()?,
                    ];
                    if !self.certified_bilinear_loft_side(face.surface, expected)? {
                        return Ok(None);
                    }
                }
                _ => return Ok(None),
            }
        }
        if represented_lower_edges
            .iter()
            .enumerate()
            .any(|(span, represented)| *represented != ring_edges[span])
        {
            return Ok(None);
        }

        let mapped_reference = ordered_layers.last().expect("loft has an upper layer")[0];
        let height_axis =
            self.vertex_ref(mapped_reference)?.represented_point()? - &reference_point;
        let project = loft_projection(lower_u, lower_v);
        let mut profiles = reserved_geometry_buffer(layers.len())?;
        let mut contours = reserved_geometry_buffer(layers.len())?;
        for (layer, ordered) in ordered_layers.iter().enumerate() {
            let baseline = reference_point.clone() + height_axis.clone() * &layers[layer].0;
            let points =
                collect_geometry(ordered.iter().map(|vertex| {
                    project(self.vertex_ref(*vertex)?.represented_point()?, &baseline)
                }))?;
            let contour = loft_contour(&points)?;
            let area = contour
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
            profiles.push(points);
            contours.push(contour);
        }
        let mut spans = reserved_geometry_buffer(layers.len() - 1)?;
        let mut parameter_volume = Real::zero();
        // A lower ring is consumed once. Only a shared intermediate
        // upper ring can still be needed by a later span.
        for (span, profile) in contours.into_iter().take(layers.len() - 1).enumerate() {
            let lower = std::mem::take(&mut profiles[span]);
            let upper = &profiles[span + 1];
            let scale = certified_homothetic_loft_scale(&lower, upper)?;
            if scale.is_none() && !certified_convex_loft_interpolation(&lower, upper)? {
                return Ok(None);
            }
            let interpolation = if let Some(scale) = scale {
                let translation = CurvePoint2::new(
                    upper[0].x() - &scale * lower[0].x(),
                    upper[0].y() - &scale * lower[0].y(),
                );
                Some(CertifiedLoftInterpolation::Homothetic {
                    profile,
                    scale,
                    translation,
                })
            } else {
                None
            };
            let area_integral = loft_parameter_area_integral(&lower, upper)?;
            let interpolation = match interpolation {
                Some(homothetic) => homothetic,
                None => CertifiedLoftInterpolation::ConvexCorresponding {
                    lower,
                    upper: if span + 2 == layers.len() {
                        std::mem::take(&mut profiles[span + 1])
                    } else {
                        copy_slice(upper)?
                    },
                },
            };
            let width = &layers[span + 1].0 - &layers[span].0;
            parameter_volume += &width * area_integral;
            spans.push(CertifiedLoftSpan {
                start: layers[span].0.clone(),
                end: layers[span + 1].0.clone(),
                interpolation,
            });
        }
        if decided_model_order(compare_reals(
            &parameter_volume,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != std::cmp::Ordering::Greater
        {
            return Ok(None);
        }
        Ok(Some(CertifiedLoftShell {
            origin: reference_point,
            u: lower_u.clone(),
            v: lower_v.clone(),
            height_axis,
            spans,
            parameter_volume,
        }))
    }

    /// Match parallel polygon caps through a bijection of straight
    /// connectors. Check all side faces and project both rings into the
    /// lower chart relative to matching vertices. This removes translation
    /// from the homothety test and puts it into the height axis.
    ///
    /// Return one unit span with positive integrated area for a certified
    /// homothety or convex correspondence. Missing evidence declines the
    /// pair. Numeric and predicate failures abort the search.
    pub(in crate::topology) fn certified_two_section_loft_cap_pair(
        &self,
        shell: ShellId,
        lower_face_id: FaceId,
        upper_face_id: FaceId,
    ) -> Result<Option<CertifiedLoftShell>, BuildError> {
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
        let Some((lower_u, lower_v)) = self.surface_ref(lower_face.surface)?.plane_directions()
        else {
            return Ok(None);
        };
        let Some((upper_u, upper_v)) = self.surface_ref(upper_face.surface)?.plane_directions()
        else {
            return Ok(None);
        };
        if decided_model_order(compare_reals(
            &lower_u
                .cross(lower_v)
                .cross(&upper_u.cross(upper_v))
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
        let shell_edges = self.shell_edge_set(&self.shell_ref(shell)?.faces)?;
        // A single span has exactly one connector per vertex.
        if self.shell_ref(shell)?.faces.len() != count + 2
            || shell_edges.len() != lower_edges.len() + upper_edges.len() + count
        {
            return Ok(None);
        }
        let mut cross_edges = reserved_geometry_set(count)?;
        let mut correspondence = reserved_geometry_map(count)?;
        let mut images = reserved_geometry_set(count)?;
        for edge_id in &shell_edges {
            let edge = self.edge_ref(*edge_id)?;
            let (lower, upper) = if lower_vertices.contains(&edge.start)
                && upper_vertices.contains(&edge.end)
            {
                (edge.start, edge.end)
            } else if lower_vertices.contains(&edge.end) && upper_vertices.contains(&edge.start) {
                (edge.end, edge.start)
            } else {
                continue;
            };
            if correspondence.len() == count
                || correspondence.insert(lower, upper).is_some()
                || !images.insert(upper)
            {
                return Ok(None);
            }
            cross_edges.insert(*edge_id);
        }
        if correspondence.len() != count {
            return Ok(None);
        }
        for face_id in &self.shell_ref(shell)?.faces {
            if *face_id == lower_face_id || *face_id == upper_face_id {
                continue;
            }
            let face = self.face_ref(*face_id)?;
            let Some(wire) = face.outer() else {
                return Ok(None);
            };
            let edges = self.wire_edge_set(wire)?;
            if edges.len() != 4
                || edges.intersection(&lower_edges).count() != 1
                || edges.intersection(&upper_edges).count() != 1
                || edges.intersection(&cross_edges).count() != 2
            {
                return Ok(None);
            }
        }

        let reference = *lower_vertices.iter().min().expect("loft cap has vertices");
        let mapped_reference = correspondence[&reference];
        let reference_point = self.vertex_ref(reference)?.represented_point()?.clone();
        let mapped_reference_point = self
            .vertex_ref(mapped_reference)?
            .represented_point()?
            .clone();
        let extrusion = &mapped_reference_point - &reference_point;
        for edge_id in &lower_edges {
            let edge = self.edge_ref(*edge_id)?;
            let mapped_start = correspondence[&edge.start];
            let mapped_end = correspondence[&edge.end];
            if !upper_edges.iter().any(|candidate| {
                let candidate = &self.edges[candidate.index()];
                (candidate.start == mapped_start && candidate.end == mapped_end)
                    || (candidate.start == mapped_end && candidate.end == mapped_start)
            }) {
                return Ok(None);
            }
        }

        for face_id in &self.shell_ref(shell)?.faces {
            if *face_id == lower_face_id || *face_id == upper_face_id {
                continue;
            }
            let face = self.face_ref(*face_id)?;
            match self.surface_ref(face.surface)?.kind() {
                SurfaceKind::Plane => {}
                SurfaceKind::RationalBezier => {
                    let wire = self.wire_ref(face.outer().expect("loft side has an outer wire"))?;
                    let mut lower_edge_id = None;
                    for id in &wire.edge_uses {
                        let edge = self.edge_use_ref(*id)?.edge;
                        if lower_edges.contains(&edge) {
                            lower_edge_id = Some(edge);
                            break;
                        }
                    }
                    let lower_edge_id =
                        lower_edge_id.expect("certified loft side has one lower edge");
                    let lower_edge = self.edge_ref(lower_edge_id)?;
                    let expected = [
                        self.vertex_ref(lower_edge.start)?.represented_point()?,
                        self.vertex_ref(lower_edge.end)?.represented_point()?,
                        self.vertex_ref(correspondence[&lower_edge.start])?
                            .represented_point()?,
                        self.vertex_ref(correspondence[&lower_edge.end])?
                            .represented_point()?,
                    ];
                    if !self.certified_bilinear_loft_side(face.surface, expected)? {
                        return Ok(None);
                    }
                }
                _ => return Ok(None),
            }
        }

        let project = loft_projection(lower_u, lower_v);
        let mut ordered_vertices = collect_geometry(
            lower_wire
                .edge_uses
                .iter()
                .map(|use_id| self.directed_vertices(*use_id).map(|vertices| vertices.0)),
        )?;
        ordered_vertices.reverse();
        let lower_points = collect_geometry(ordered_vertices.iter().map(|vertex| {
            project(
                self.vertex_ref(*vertex)?.represented_point()?,
                &reference_point,
            )
        }))?;
        let upper_points = collect_geometry(ordered_vertices.iter().map(|vertex| {
            project(
                self.vertex_ref(correspondence[vertex])?
                    .represented_point()?,
                &mapped_reference_point,
            )
        }))?;
        let profile = loft_contour(&lower_points)?;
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
        let scale = certified_homothetic_loft_scale(&lower_points, &upper_points)?;
        if scale.is_none() && !certified_convex_loft_interpolation(&lower_points, &upper_points)? {
            return Ok(None);
        }
        let parameter_area_integral = loft_parameter_area_integral(&lower_points, &upper_points)?;
        let interpolation = if let Some(scale) = scale {
            CertifiedLoftInterpolation::Homothetic {
                profile,
                scale,
                translation: CurvePoint2::new(Real::zero(), Real::zero()),
            }
        } else {
            CertifiedLoftInterpolation::ConvexCorresponding {
                lower: lower_points,
                upper: upper_points,
            }
        };
        if decided_model_order(compare_reals(
            &parameter_area_integral,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != std::cmp::Ordering::Greater
        {
            return Ok(None);
        }
        Ok(Some(CertifiedLoftShell {
            origin: reference_point,
            u: lower_u.clone(),
            v: lower_v.clone(),
            height_axis: extrusion,
            spans: geometry_vec([CertifiedLoftSpan {
                start: Real::zero(),
                end: Real::one(),
                interpolation,
            }])?,
            parameter_volume: parameter_area_integral,
        }))
    }

    /// Require a 2 × 2 tensor with one common positive weight. Match its
    /// corners to the lower and upper edge endpoints up to square symmetry,
    /// preserving which corners are adjacent. Strict equality failures
    /// propagate. A differently parameterized wall can miss this test.
    pub(in crate::topology) fn certified_bilinear_loft_side(
        &self,
        surface_id: SurfaceId,
        expected: [&Point3; 4],
    ) -> Result<bool, BuildError> {
        let Some(controls) = self.surface_ref(surface_id)?.bilinear_corners()? else {
            return Ok(false);
        };
        /// Swap the two chart axes and independently reverse either one.
        const SYMMETRIES: [[usize; 4]; 8] = [
            [0, 1, 2, 3],
            [1, 0, 3, 2],
            [2, 3, 0, 1],
            [3, 2, 1, 0],
            [0, 2, 1, 3],
            [2, 0, 3, 1],
            [1, 3, 0, 2],
            [3, 1, 2, 0],
        ];
        for symmetry in SYMMETRIES {
            let mut matches = true;
            for index in 0..4 {
                if !points_equal(controls[index], expected[symmetry[index]])? {
                    matches = false;
                    break;
                }
            }
            if matches {
                return Ok(true);
            }
        }
        Ok(false)
    }
}

/// Refusing a certificate during archive replay is a build error.
/// No other optional shell proof may silently take its place. Retry
/// the same bytes and recover every span and its exact volume.
#[cfg(test)]
#[test]
fn loft_storage_replay() {
    use crate::{ArchiveLimits, LoftSection, PersistenceError, RawModel, builder};
    let sections = [0, 1, 2].map(|i| LoftSection {
        z: (3 * i).into(),
        profile: [(-5, -1), (5, -1), (5, 1), (-5, 1)]
            .map(|(x, y)| {
                let (x, y) = match i {
                    0 => (x, y),
                    1 => (-y, x),
                    _ => (-x, -y),
                };
                Point2::new(x.into(), y.into())
            })
            .to_vec(),
    });
    for count in [2, 3] {
        let archive = builder::loft(&sections[..count])
            .unwrap()
            .model()
            .to_json()
            .unwrap();
        let replay = || {
            RawModel::from_json(&archive, &ArchiveLimits::default())
                .unwrap()
                .validate()
        };
        use crate::reservation::{with_refused_layout, with_refused_reservation};
        let check = |failure: Result<crate::Model, PersistenceError>| {
            assert!(
                matches!(
                    failure,
                    Err(PersistenceError::Build(BuildError::Geometry(
                        GeometryError::Numeric(hyperreal::Problem::Exhausted)
                    )))
                ),
                "{:?}",
                failure.err()
            );
        };
        check(with_refused_layout::<CertifiedLoftSpan, _>(
            Some(count - 1),
            0,
            replay,
        ));
        check(with_refused_reservation::<(VertexId, VertexId), _>(
            0, replay,
        ));
        check(with_refused_layout::<CurvePoint2, _>(Some(4), 0, replay));
        if count == 3 {
            check(with_refused_layout::<Vec<CurvePoint2>, _>(
                Some(count),
                0,
                replay,
            ));
            check(with_refused_layout::<Contour2, _>(Some(count), 0, replay));
            check(with_refused_layout::<HashSet<EdgeId>, _>(
                Some(count - 1),
                1,
                replay,
            ));
            check(with_refused_reservation::<(VertexId, usize), _>(0, replay));
            // Project all three rings before copying the shared middle
            // section into the first of the two convex spans.
            check(with_refused_layout::<CurvePoint2, _>(Some(4), 3, replay));
        }
        let model = replay().unwrap();
        assert_eq!(model.to_json().unwrap(), archive);
        assert_eq!(
            model.solids().next().unwrap().volume().unwrap(),
            Real::from(40 * (count as i32 - 1))
        );
    }
}
