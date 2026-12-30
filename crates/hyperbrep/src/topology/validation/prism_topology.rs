//! Cap groups, wall connectivity and orientation witnesses for closed shells.

use crate::reservation::{
    collect_geometry, geometry_entry, geometry_table, geometry_vec, insert_geometry, push_geometry,
    reserved_geometry_buffer, reserved_geometry_map, reserved_geometry_set,
};
use crate::topology::*;
use std::collections::hash_map::Entry;

/// A nonbranching chain between the first and second cap boundaries.
/// Intermediate vertices may split a straight generator of the prism.
pub(in crate::topology) struct PrismCrossPath {
    /// Edge IDs in walk order, independent of each edge's stored direction.
    pub(in crate::topology) edges: Vec<EdgeId>,
    /// Sum of directed, trimmed displacements from the first cap to the second.
    pub(in crate::topology) displacement: Vector3,
}

/// Append a face position to its first coincident group or start a
/// singleton. Keep the allocation work outside the plane comparison
/// frame, which can call into exact arithmetic on every candidate.
#[inline(never)]
fn add_plane_member(
    groups: &mut Vec<Vec<usize>>,
    position: Option<usize>,
    index: usize,
) -> Result<(), GeometryError> {
    match position {
        Some(position) => push_geometry(&mut groups[position], index),
        None => push_geometry(groups, geometry_vec([index])?),
    }
}

impl ArenaModelBuilder {
    /// Proves finite straight connections between cap boundaries. A split
    /// axial edge may be a chain, but it may neither branch nor backtrack.
    /// Visit starts by increasing ID. Starts without a straight incident
    /// edge contribute no path. Every non-cap line or translation edge must
    /// belong to exactly one path ending at a distinct second-cap vertex.
    /// Failed incidence or path reservations abort this candidate search.
    pub(in crate::topology) fn prism_cross_paths(
        &self,
        faces: &[FaceId],
        first_vertices: &HashSet<VertexId>,
        second_vertices: &HashSet<VertexId>,
        first_edges: &HashSet<EdgeId>,
        second_edges: &HashSet<EdgeId>,
    ) -> Result<Option<Vec<PrismCrossPath>>, BuildError> {
        let mut adjacency = HashMap::<VertexId, Vec<EdgeId>>::new();
        for id in self.shell_edge_set(faces)? {
            if first_edges.contains(&id) || second_edges.contains(&id) {
                continue;
            }
            let edge = self.edge_ref(id)?;
            if !matches!(
                self.curve_ref(edge.curve)?.kind(),
                Curve3Kind::Line | Curve3Kind::Translation
            ) {
                continue;
            }
            push_geometry(geometry_entry(&mut adjacency, edge.start)?.or_default(), id)?;
            push_geometry(geometry_entry(&mut adjacency, edge.end)?.or_default(), id)?;
        }
        let mut starts = geometry_table(first_vertices.iter().copied())?;
        starts.sort_unstable();
        let mut visited = HashSet::new();
        let mut ends = HashSet::new();
        let mut paths = Vec::new();
        for start in starts {
            let Some(outgoing) = adjacency.get(&start) else {
                continue;
            };
            let [first_edge] = outgoing.as_slice() else {
                return Ok(None);
            };
            let mut current = start;
            let mut next = *first_edge;
            let mut edges = Vec::new();
            let mut displacement = Vector3::from_xyz(Real::zero(), Real::zero(), Real::zero());
            let mut direction = None;
            loop {
                if !insert_geometry(&mut visited, next)? {
                    return Ok(None);
                }
                let edge = self.edge_ref(next)?;
                let Some(delta) = self.prism_cross_edge_translation(edge, current)? else {
                    return Ok(None);
                };
                if let Some(direction) = &direction {
                    if !real_values_equal(&delta.cross(direction).norm_squared(), &Real::zero())?
                        || decided_model_order(compare_reals(
                            &delta.dot(direction),
                            &Real::zero(),
                            crate::STRICT_PREDICATES,
                        ))? != std::cmp::Ordering::Greater
                    {
                        return Ok(None);
                    }
                } else {
                    if decided_model_order(compare_reals(
                        &delta.norm_squared(),
                        &Real::zero(),
                        crate::STRICT_PREDICATES,
                    ))? != std::cmp::Ordering::Greater
                    {
                        return Ok(None);
                    }
                    direction = Some(delta.clone());
                }
                displacement = displacement + delta;
                push_geometry(&mut edges, next)?;
                current = if current == edge.start {
                    edge.end
                } else {
                    edge.start
                };
                let incident = &adjacency[&current];
                if second_vertices.contains(&current) {
                    if incident.len() != 1 || !insert_geometry(&mut ends, current)? {
                        return Ok(None);
                    }
                    break;
                }
                if first_vertices.contains(&current) || incident.len() != 2 {
                    return Ok(None);
                }
                next = if incident[0] == next {
                    incident[1]
                } else {
                    incident[0]
                };
            }
            push_geometry(
                &mut paths,
                PrismCrossPath {
                    edges,
                    displacement,
                },
            )?;
        }
        if adjacency
            .values()
            .flatten()
            .any(|edge| !visited.contains(edge))
        {
            return Ok(None);
        }
        Ok(Some(paths))
    }

    /// Reads the certified displacement of a cross edge without requiring
    /// independent coordinates for its retained origin. Existing represented
    /// edges keep their direct coordinate path.
    pub(in crate::topology) fn prism_cross_edge_translation(
        &self,
        edge: &Edge,
        first: VertexId,
    ) -> Result<Option<Vector3>, BuildError> {
        let (start, end) = (
            self.vertex_ref(edge.start)?.point(),
            self.vertex_ref(edge.end)?.point(),
        );
        let displacement =
            if let (Some(start), Some(end)) = (start.try_coordinates(), end.try_coordinates()) {
                end - start
            } else {
                let curve = self.curve_ref(edge.curve)?;
                let displacement = if let Some(line) = curve.translation_geometry() {
                    line.displacement.clone()
                } else if let Some((start, end)) = curve.line_endpoints() {
                    end - start
                } else {
                    return Ok(None);
                };
                let Some((a, b)) = edge.domain.try_real_endpoints() else {
                    return Ok(None);
                };
                displacement * (b - a)
            };
        Ok(Some(if first == edge.start {
            displacement
        } else {
            -displacement
        }))
    }

    /// Prove a translation between horizontal caps with one boundary
    /// each. Recover its horizontal drift per unit height. Two levels
    /// alone prove neither the cap pairing nor a constant footprint.
    /// Missing prism or cap evidence returns `None`. After a pair is
    /// selected, the upper contour must use lines or circular arcs.
    /// Other carriers report `UnsupportedEdgeUseAgreement`. Unavailable
    /// coordinates, undecided predicates and reservation failures propagate.
    pub(in crate::topology) fn certified_z_prism_shell(
        &self,
        shell: ShellId,
    ) -> Result<Option<CertifiedZPrismShell>, BuildError> {
        if !self.certify_simple_prism_shell(shell)?
            && !self.certify_internally_partitioned_prism_shell(shell)?
            && !self.certify_curved_prism_shell(shell)?
        {
            return Ok(None);
        }
        let faces = &self.shell_ref(shell)?.faces;
        let groups = self.canonical_prism_face_groups(faces)?;
        let mut horizontal = Vec::new();
        for group in &groups {
            let face = self.face_ref(faces[group[0]])?;
            let plane = self
                .canonical_prism_plane(face.surface)?
                .expect("canonical plane group");
            let (u, v) = plane.plane_directions().expect("canonical plane");
            if real_values_equal(&u.0[2], &Real::zero())?
                && real_values_equal(&v.0[2], &Real::zero())?
            {
                push_geometry(
                    &mut horizontal,
                    (
                        plane.plane_origin().expect("canonical plane").z.clone(),
                        group,
                    ),
                )?;
            }
        }
        let [first, second] = horizontal.as_slice() else {
            return Ok(None);
        };
        let ((z_min, lower), (z_max, upper)) = match decided_model_order(compare_reals(
            &first.0,
            &second.0,
            crate::STRICT_PREDICATES,
        ))? {
            std::cmp::Ordering::Less => (first, second),
            std::cmp::Ordering::Greater => (second, first),
            std::cmp::Ordering::Equal => return Ok(None),
        };
        let Some(translation) = self.certify_prism_cap_pair(faces, lower, upper)? else {
            return Ok(None);
        };
        let bottom = self
            .cap_boundary_use_loops(faces, lower)?
            .expect("certified cap boundary");
        let top = self
            .cap_boundary_use_loops(faces, upper)?
            .expect("certified cap boundary");
        if bottom.len() != 1 || top.len() != 1 {
            return Ok(None);
        }
        let mut segments = reserved_geometry_buffer(top[0].len())?;
        for edge_use in &top[0] {
            let (start, end) = self.directed_vertices(*edge_use)?;
            segments.push(self.projected_cap_segment(
                *edge_use,
                self.vertex_ref(start)?.represented_point()?,
                self.vertex_ref(end)?.represented_point()?,
            )?);
        }
        let height = z_max - z_min;
        Ok(Some(CertifiedZPrismShell {
            dx_dz: (&translation.0[0] / &height).map_err(GeometryError::Numeric)?,
            dy_dz: (&translation.0[1] / height).map_err(GeometryError::Numeric)?,
            contour: Contour2::try_new(segments).map_err(GeometryError::from)?,
            z_min: z_min.clone(),
            z_max: z_max.clone(),
        }))
    }

    /// Project a directed horizontal line or circular arc to XY.
    /// For an arc, use the sign of the radial vector crossed with the
    /// directed initial tangent to select traversal. Reject a displaced
    /// center, zero turn or unsupported carrier.
    pub(in crate::topology) fn projected_cap_segment(
        &self,
        edge_use_id: EdgeUseId,
        start: &Point3,
        end: &Point3,
    ) -> Result<Segment2, BuildError> {
        let edge_use = self.edge_use_ref(edge_use_id)?;
        let edge = self.edge_ref(edge_use.edge)?;
        let curve = self.curve_ref(edge.curve)?;
        match curve.kind() {
            Curve3Kind::Line => Ok(Segment2::Line(
                LineSeg2::try_new(
                    CurvePoint2::new(start.x.clone(), start.y.clone()),
                    CurvePoint2::new(end.x.clone(), end.y.clone()),
                )
                .map_err(GeometryError::from)?,
            )),
            Curve3Kind::CircleArc => {
                let Curve3ExactData::EllipseArc(data) = curve.exact_data() else {
                    unreachable!("circle kind carries ellipse-arc exact data");
                };
                require_real_equal(&data.center.z, &start.z, BuildError::EdgeUseSupportMismatch)?;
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
                    std::cmp::Ordering::Equal => {
                        return Err(BuildError::EdgeUseSupportMismatch);
                    }
                };
                Ok(Segment2::Arc(
                    CircularArc2::try_from_center(
                        CurvePoint2::new(start.x.clone(), start.y.clone()),
                        CurvePoint2::new(end.x.clone(), end.y.clone()),
                        CurvePoint2::new(data.center.x, data.center.y),
                        clockwise,
                    )
                    .map_err(GeometryError::from)?,
                ))
            }
            _ => Err(BuildError::UnsupportedEdgeUseAgreement {
                curve: curve.kind(),
                pcurve: self.pcurve_ref(edge_use.pcurve)?.kind(),
                surface: SurfaceKind::Plane,
            }),
        }
    }

    /// Group native planar faces by coincident support, irrespective
    /// of orientation or adjacency. Return indices into `faces` in first
    /// encounter order. Skip other families and propagate predicate errors.
    pub(in crate::topology) fn planar_face_groups(
        &self,
        faces: &[FaceId],
    ) -> Result<Vec<Vec<usize>>, BuildError> {
        let mut groups = Vec::<Vec<usize>>::new();
        for (index, face_id) in faces.iter().enumerate() {
            let face = self.face_ref(*face_id)?;
            if self.surface_ref(face.surface)?.kind() != SurfaceKind::Plane {
                continue;
            }
            let mut position = None;
            // The first member already names the representative plane.
            for (index, group) in groups.iter().enumerate() {
                let surface = self.face_ref(faces[group[0]])?.surface;
                if surface == face.surface
                    || self
                        .surface_ref(surface)?
                        .planes_coincident(self.surface_ref(face.surface)?)?
                {
                    position = Some(index);
                    break;
                }
            }
            add_plane_member(&mut groups, position, index)?;
        }
        Ok(groups)
    }

    /// Use a plane directly or recover a planar support from an admitted
    /// affine tensor grid. The plane frame need not be the original chart,
    /// so a curved cap pcurve needs its own frame check. A refused
    /// lattice buffer propagates as a geometry error.
    pub(in crate::topology) fn canonical_prism_plane(
        &self,
        surface: SurfaceId,
    ) -> Result<Option<Surface>, BuildError> {
        let surface = self.surface_ref(surface)?;
        match surface.kind() {
            SurfaceKind::Plane => Ok(Some(surface.clone())),
            SurfaceKind::RationalBezier | SurfaceKind::Nurbs => {
                if surface.affine_tensor_image()?.is_none() {
                    return Ok(None);
                }
                surface.canonical_plane().map_err(BuildError::from)
            }
            SurfaceKind::Cylinder
            | SurfaceKind::Sphere
            | SurfaceKind::Cone
            | SurfaceKind::Torus
            | SurfaceKind::Extrusion
            | SurfaceKind::Revolution => Ok(None),
        }
    }

    /// Group candidate caps by coincident canonical plane, skipping
    /// other faces. Use the native plane grouping when all faces are
    /// planar. Group entries are positions in the supplied face slice.
    pub(in crate::topology) fn canonical_prism_face_groups(
        &self,
        faces: &[FaceId],
    ) -> Result<Vec<Vec<usize>>, BuildError> {
        let mut only_native_planes = true;
        for face in faces {
            if self.surface_ref(self.face_ref(*face)?.surface)?.kind() != SurfaceKind::Plane {
                only_native_planes = false;
                break;
            }
        }
        if only_native_planes {
            return self.planar_face_groups(faces);
        }
        let mut groups = Vec::<Vec<usize>>::new();
        let mut group_planes = Vec::<Surface>::new();
        for (index, face_id) in faces.iter().enumerate() {
            let face = self.face_ref(*face_id)?;
            let Some(plane) = self.canonical_prism_plane(face.surface)? else {
                continue;
            };
            let mut position = None;
            for (group_index, group_plane) in group_planes.iter().enumerate() {
                if group_plane.planes_coincident(&plane)? {
                    position = Some(group_index);
                    break;
                }
            }
            if position.is_none() {
                push_geometry(&mut group_planes, plane)?;
            }
            add_plane_member(&mut groups, position, index)?;
        }
        Ok(groups)
    }

    /// Cancel edges used twice inside the group and follow the remaining
    /// directed uses from the least remaining use ID. The enclosing
    /// shell supplies opposite incidence. Decline multiplicity above two,
    /// an empty boundary, branching, a missing successor or a repeated use.
    /// A refused edge map, successor table or loop vector aborts the
    /// search. Finding the next least ID scans the remaining table once
    /// per loop, which can take quadratic time for many short loops.
    pub(in crate::topology) fn cap_boundary_use_loops(
        &self,
        faces: &[FaceId],
        group: &[usize],
    ) -> Result<Option<Vec<Vec<EdgeUseId>>>, BuildError> {
        // One occurrence is exposed, a second cancels it. Finish reading
        // the IDs before declining a group with higher multiplicity.
        let mut uses_by_edge = HashMap::<EdgeId, Option<EdgeUseId>>::new();
        let mut excess = false;
        for index in group {
            let face = self.face_ref(faces[*index])?;
            for wire in face.boundary_wires() {
                for edge_use in &self.wire_ref(*wire)?.edge_uses {
                    let edge = self.edge_use_ref(*edge_use)?.edge;
                    match geometry_entry(&mut uses_by_edge, edge)? {
                        Entry::Vacant(slot) => {
                            slot.insert(Some(*edge_use));
                        }
                        Entry::Occupied(mut slot) => {
                            excess |= slot.get_mut().take().is_none();
                        }
                    }
                }
            }
        }
        if excess {
            return Ok(None);
        }
        let count = uses_by_edge.values().flatten().count();
        if count == 0 {
            return Ok(None);
        }
        // Unique outgoing uses are also the work list. Removing a start
        // consumes its use, so a repeated visit cannot close a second loop.
        let mut outgoing = reserved_geometry_map(count)?;
        for edge_use in uses_by_edge.into_values().flatten() {
            let (start, _) = self.directed_vertices(edge_use)?;
            if outgoing.insert(start, edge_use).is_some() {
                return Ok(None);
            }
        }
        let mut loops = Vec::new();
        while let Some(&first) = outgoing.values().min() {
            let (loop_start, _) = self.directed_vertices(first)?;
            let mut current = loop_start;
            let mut uses = Vec::new();
            loop {
                let Some(edge_use) = outgoing.remove(&current) else {
                    return Ok(None);
                };
                push_geometry(&mut uses, edge_use)?;
                current = self.directed_vertices(edge_use)?.1;
                if current == loop_start {
                    break;
                }
            }
            push_geometry(&mut loops, uses)?;
        }
        Ok(Some(loops))
    }

    /// Collect the directed start vertex of every use. On closed loops
    /// this includes every endpoint, even across split cap edges.
    pub(in crate::topology) fn boundary_loop_vertex_set(
        &self,
        loops: &[Vec<EdgeUseId>],
    ) -> Result<HashSet<VertexId>, BuildError> {
        let mut ids = reserved_geometry_set(loops.iter().map(Vec::len).sum())?;
        for edge_use in loops.iter().flatten() {
            ids.insert(self.directed_vertices(*edge_use)?.0);
        }
        Ok(ids)
    }

    /// Collect spatial edge identities across all supplied cap loops.
    /// Direction and repeated incidence do not affect membership.
    pub(in crate::topology) fn boundary_loop_edge_set(
        &self,
        loops: &[Vec<EdgeUseId>],
    ) -> Result<HashSet<EdgeId>, BuildError> {
        let mut ids = reserved_geometry_set(loops.iter().map(Vec::len).sum())?;
        for edge_use in loops.iter().flatten() {
            ids.insert(self.edge_use_ref(*edge_use)?.edge);
        }
        Ok(ids)
    }

    /// Test two nonempty parallel cap groups for disjoint boundaries
    /// and at least two straight connecting chains of equal displacement.
    /// Check the axial range and angular span of cylindrical walls. Join
    /// compatible lateral fragments across internal split edges, then
    /// require each wall group to have one loop with two complete chains
    /// and edges from both caps. Callers check admissible supports before
    /// this topology test. It does not compute signed volume.
    /// Return the displacement from the first cap to the second on
    /// success, `None` for a mismatch and an error for failed decisions
    /// or storage reservations. This test does not establish a complete
    /// material profile or bound the work of comparing supports.
    pub(in crate::topology) fn certify_prism_cap_pair(
        &self,
        faces: &[FaceId],
        first_group: &[usize],
        second_group: &[usize],
    ) -> Result<Option<Vector3>, BuildError> {
        let Some(first_boundary) = self.cap_boundary_use_loops(faces, first_group)? else {
            return Ok(None);
        };
        let Some(second_boundary) = self.cap_boundary_use_loops(faces, second_group)? else {
            return Ok(None);
        };
        let first_count = first_boundary.iter().map(Vec::len).sum::<usize>();
        let second_count = second_boundary.iter().map(Vec::len).sum::<usize>();
        if first_count < 2 || second_count < 2 {
            return Ok(None);
        }
        let first_face = self.face_ref(faces[first_group[0]])?;
        let second_face = self.face_ref(faces[second_group[0]])?;
        let Some(first_surface) = self.canonical_prism_plane(first_face.surface)? else {
            return Ok(None);
        };
        let Some(second_surface) = self.canonical_prism_plane(second_face.surface)? else {
            return Ok(None);
        };
        let Some((first_u, first_v)) = first_surface.plane_directions() else {
            unreachable!("canonical prism support is a plane");
        };
        let Some((second_u, second_v)) = second_surface.plane_directions() else {
            unreachable!("canonical prism support is a plane");
        };
        if decided_model_order(compare_reals(
            &first_u
                .cross(first_v)
                .cross(&second_u.cross(second_v))
                .norm_squared(),
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != std::cmp::Ordering::Equal
        {
            return Ok(None);
        }

        let first_vertices = self.boundary_loop_vertex_set(&first_boundary)?;
        let second_vertices = self.boundary_loop_vertex_set(&second_boundary)?;
        if !first_vertices.is_disjoint(&second_vertices) {
            return Ok(None);
        }
        let first_edges = self.boundary_loop_edge_set(&first_boundary)?;
        let second_edges = self.boundary_loop_edge_set(&second_boundary)?;
        let Some(cross_paths) = self.prism_cross_paths(
            faces,
            &first_vertices,
            &second_vertices,
            &first_edges,
            &second_edges,
        )?
        else {
            return Ok(None);
        };
        if cross_paths.len() < 2 {
            return Ok(None);
        }
        let translation = &cross_paths[0].displacement;
        for path in &cross_paths[1..] {
            if !vectors_equal(translation, &path.displacement)? {
                return Ok(None);
            }
        }
        let mut cross_edges =
            reserved_geometry_set(cross_paths.iter().map(|path| path.edges.len()).sum())?;
        for path in &cross_paths {
            cross_edges.extend(path.edges.iter().copied());
        }
        let mut lateral_indices = Vec::new();
        for index in 0..faces.len() {
            if !first_group.contains(&index) && !second_group.contains(&index) {
                push_geometry(&mut lateral_indices, index)?;
            }
        }
        for index in &lateral_indices {
            let face_id = faces[*index];
            let surface = self.surface_ref(self.face_ref(face_id)?.surface)?;
            let Some(cylinder) = surface.cylindrical_geometry() else {
                continue;
            };
            // Cylinder support is invariant under this translation. Rectangular
            // trim images then prove that its whole lateral face, not merely
            // its corner vertices, connects these two normal cap planes.
            if !real_values_equal(
                &cylinder.axis.cross(translation).norm_squared(),
                &Real::zero(),
            )? || !real_values_equal(
                &cylinder.axis.cross(&first_u.cross(first_v)).norm_squared(),
                &Real::zero(),
            )? {
                return Ok(None);
            }
            let Some((u_min, u_max, v_min, v_max)) = self.cylinder_face_rectangle(face_id)? else {
                return Ok(None);
            };
            if decided_model_order(compare_reals(
                &(&u_max - &u_min),
                &Real::tau(),
                crate::STRICT_PREDICATES,
            ))? == std::cmp::Ordering::Greater
            {
                return Ok(None);
            }
            let a = (first_surface.plane_origin().expect("cap plane") - cylinder.origin)
                .dot(cylinder.axis);
            let b = (second_surface.plane_origin().expect("cap plane") - cylinder.origin)
                .dot(cylinder.axis);
            let (lower, upper) = exact_real_min_max(&[a, b])?;
            if !real_values_equal(&v_min, &lower)? || !real_values_equal(&v_max, &upper)? {
                return Ok(None);
            }
        }
        let lateral_edges = collect_geometry(
            lateral_indices
                .iter()
                .map(|index| self.face_edge_set(faces[*index])),
        )?;
        let mut remaining = reserved_geometry_set(lateral_indices.len())?;
        remaining.extend(0..lateral_indices.len());
        let mut lateral_groups = Vec::<Vec<usize>>::new();
        while let Some(seed) = remaining.iter().min().copied() {
            remaining.remove(&seed);
            let mut members = geometry_vec([seed])?;
            loop {
                let mut attached = None;
                for candidate in remaining.iter().copied() {
                    let candidate_face = self.face_ref(faces[lateral_indices[candidate]])?;
                    let candidate_surface = candidate_face.surface;
                    let mut joins = false;
                    for member in &members {
                        // Grouping requires a shared internal split edge. Rule
                        // out missing incidence before comparing whole supports;
                        // no geometric answer can change that topological fact.
                        if !lateral_edges[candidate]
                            .intersection(&lateral_edges[*member])
                            .any(|edge| {
                                !matches!(
                                    self.curve_ref(
                                        self.edge_ref(*edge).expect("validated face edge").curve
                                    )
                                    .expect("validated edge curve")
                                    .kind(),
                                    Curve3Kind::Line
                                        | Curve3Kind::Translation
                                        | Curve3Kind::CircleArc
                                )
                            })
                        {
                            continue;
                        }
                        let member_face = self.face_ref(faces[lateral_indices[*member]])?;
                        let supports_equal = candidate_surface == member_face.surface
                            || (self.surface_ref(candidate_surface)?.kind() == SurfaceKind::Plane
                                && self.surface_ref(member_face.surface)?.kind()
                                    == SurfaceKind::Plane
                                && self
                                    .surface_ref(candidate_surface)?
                                    .planes_coincident(self.surface_ref(member_face.surface)?)?);
                        if supports_equal {
                            joins = true;
                            break;
                        }
                    }
                    if joins {
                        attached = Some(candidate);
                        break;
                    }
                }
                let Some(attached) = attached else {
                    break;
                };
                remaining.remove(&attached);
                push_geometry(&mut members, attached)?;
            }
            for member in &mut members {
                *member = lateral_indices[*member];
            }
            push_geometry(&mut lateral_groups, members)?;
        }
        for group in lateral_groups {
            let Some(boundaries) = self.cap_boundary_use_loops(faces, &group)? else {
                return Ok(None);
            };
            if boundaries.len() != 1 {
                return Ok(None);
            }
            let edges = self.boundary_loop_edge_set(&boundaries)?;
            let first_count = edges.intersection(&first_edges).count();
            let second_count = edges.intersection(&second_edges).count();
            let cross_count = edges.intersection(&cross_edges).count();
            if cross_paths.iter().any(|path| {
                let covered = path
                    .edges
                    .iter()
                    .filter(|edge| edges.contains(edge))
                    .count();
                covered != 0 && covered != path.edges.len()
            }) {
                return Ok(None);
            }
            if first_count == 0
                || second_count == 0
                || cross_paths
                    .iter()
                    .filter(|path| path.edges.iter().all(|edge| edges.contains(edge)))
                    .count()
                    != 2
                || edges.len() != first_count + second_count + cross_count
            {
                return Ok(None);
            }
        }
        Ok(cross_paths.into_iter().next().map(|path| path.displacement))
    }

    /// Collect the start vertices in wire traversal order into a set.
    /// Closure supplies each directed end as the next start.
    pub(in crate::topology) fn wire_vertex_set(
        &self,
        wire: WireId,
    ) -> Result<HashSet<VertexId>, BuildError> {
        let uses = &self.wire_ref(wire)?.edge_uses;
        let mut vertices = reserved_geometry_set(uses.len())?;
        for id in uses {
            vertices.insert(self.directed_vertices(*id)?.0);
        }
        Ok(vertices)
    }

    /// Collect distinct vertex IDs from the outer loop and every hole.
    pub(in crate::topology) fn face_boundary_vertex_set(
        &self,
        face: &Face,
    ) -> Result<HashSet<VertexId>, BuildError> {
        let mut vertices = HashSet::new();
        self.include_face_vertices(face, &mut vertices)?;
        Ok(vertices)
    }

    /// Traverse every wire once. Grow the caller's union only for new
    /// directed starts, including vertices on the inner boundaries.
    /// On a failed lookup or reservation, discard the partial union.
    pub(super) fn include_face_vertices(
        &self,
        face: &Face,
        vertices: &mut HashSet<VertexId>,
    ) -> Result<(), BuildError> {
        for wire in face.boundary_wires() {
            for id in &self.wire_ref(*wire)?.edge_uses {
                insert_geometry(vertices, self.directed_vertices(*id)?.0)?;
            }
        }
        Ok(())
    }

    /// Discard traversal and multiplicity to identify shared wire edges.
    pub(in crate::topology) fn wire_edge_set(
        &self,
        wire: WireId,
    ) -> Result<HashSet<EdgeId>, BuildError> {
        let uses = &self.wire_ref(wire)?.edge_uses;
        let mut edges = reserved_geometry_set(uses.len())?;
        for id in uses {
            edges.insert(self.edge_use_ref(*id)?.edge);
        }
        Ok(edges)
    }

    /// Union edge identities on all boundary wires of the supplied faces,
    /// including edges internal to a coplanar group.
    pub(in crate::topology) fn shell_edge_set(
        &self,
        faces: &[FaceId],
    ) -> Result<HashSet<EdgeId>, BuildError> {
        let mut edges = HashSet::new();
        for face in faces {
            let face = self.face_ref(*face)?;
            for wire in face.boundary_wires() {
                for id in &self.wire_ref(*wire)?.edge_uses {
                    insert_geometry(&mut edges, self.edge_use_ref(*id)?.edge)?;
                }
            }
        }
        Ok(edges)
    }

    /// Union vertex identities across shell faces without evaluating
    /// their locations. A boundaryless shell can have an empty set.
    pub(in crate::topology) fn shell_vertex_set(
        &self,
        shell: ShellId,
    ) -> Result<HashSet<VertexId>, BuildError> {
        let mut vertices = HashSet::new();
        for face_id in &self.shell_ref(shell)?.faces {
            self.include_face_vertices(self.face_ref(*face_id)?, &mut vertices)?;
        }
        Ok(vertices)
    }

    /// Use the least vertex ID as a deterministic boundary witness for
    /// Boolean cavity assignment. Require scalar coordinates. Return
    /// `EmptyShell` when no vertex is available, even on a closed surface.
    pub(crate) fn shell_representative_point(&self, shell: ShellId) -> Result<Point3, BuildError> {
        let vertex = self
            .shell_vertex_set(shell)?
            .into_iter()
            .min()
            .ok_or(BuildError::EmptyShell)?;
        Ok(self.vertex_ref(vertex)?.represented_point()?.clone())
    }

    /// Use a prism or oriented graph certificate for nonlinear edges
    /// when available. Otherwise sum directed triangle fans or planar
    /// wire integrals and compare with zero under strict predicates.
    /// The fan sign is authoritative for planar polygonal boundaries.
    /// Admission handles recognized lofts, sweeps and tensor graphs with
    /// their own orientation proofs before falling back to this routine.
    pub(crate) fn shell_orientation(
        &self,
        shell: ShellId,
    ) -> Result<std::cmp::Ordering, BuildError> {
        let mut curved = false;
        'faces: for face_id in &self.shell_ref(shell)?.faces {
            for wire_id in self.face_ref(*face_id)?.boundary_wires() {
                for use_id in &self.wire_ref(*wire_id)?.edge_uses {
                    let edge = self.edge_ref(self.edge_use_ref(*use_id)?.edge)?;
                    if self.curve_ref(edge.curve)?.kind() != Curve3Kind::Line {
                        curved = true;
                        break 'faces;
                    }
                }
            }
        }
        if curved
            && let Some((_, orientation)) = self.certified_prism_shell_and_orientation(shell)?
        {
            return Ok(orientation);
        }
        if curved
            && self
                .certified_tensor_graph_shell(shell, Orientation::Forward)?
                .is_some()
        {
            return Ok(std::cmp::Ordering::Greater);
        }
        let mut sum = Real::zero();
        for face_id in &self.shell_ref(shell)?.faces {
            let face = self.face_ref(*face_id)?;
            for wire_id in face.boundary_wires() {
                let wire = self.wire_ref(*wire_id)?;
                let points = wire.edge_uses.iter().map(|edge_use| {
                    let (start, _) = self.directed_vertices(*edge_use)?;
                    Ok::<_, BuildError>(self.vertex_ref(start)?.point())
                });
                sum += match wire_geometry::scalar_fan_six_volume(points)? {
                    Some(volume) => volume,
                    None => wire_geometry::planar_wire_six_volume(
                        self.surface_ref(face.surface)?,
                        &self.build_wire_curve_path(*wire_id)?,
                    )?,
                };
            }
        }
        let order =
            decided_model_order(compare_reals(&sum, &Real::zero(), crate::STRICT_PREDICATES))?;
        // Coplanar vertices do not imply collapse of a curved graph.
        // The builder already checks outward graphs before this fallback.
        if order.is_eq()
            && self
                .certified_tensor_graph_shell(shell, Orientation::Reversed)?
                .is_some()
        {
            return Ok(std::cmp::Ordering::Less);
        }
        Ok(order)
    }

    /// Check the complete cavity assignment proposed by Boolean assembly,
    /// including strict containment and mutual separation. Forward the
    /// original nesting failure to the caller.
    pub(crate) fn certify_void_shell_nesting(
        &self,
        outer: ShellId,
        voids: &[ShellId],
    ) -> Result<(), BuildError> {
        self.validate_void_shell_nesting(outer, voids)
    }

    /// Test whether every supporting surface is a native plane. Faces
    /// may lie on different planes and can have curved boundaries.
    pub(crate) fn shell_is_planar(&self, shell: ShellId) -> Result<bool, BuildError> {
        for face in &self.shell_ref(shell)?.faces {
            if self.surface_ref(self.face_ref(*face)?.surface)?.kind() != SurfaceKind::Plane {
                return Ok(false);
            }
        }
        Ok(true)
    }
}

/// Four generators with four collinear pieces each must survive a
/// refused path array, with every segment kept in its traversal order.
#[test]
fn prism_storage_paths() {
    use crate::reservation::with_refused_reservation;
    let sections = [0, 1, 3, 6, 10].map(|z| crate::LoftSection {
        z: Real::from(z),
        profile: [(0, 0), (3, 0), (3, 2), (0, 2)]
            .map(|(x, y)| crate::Point2::new(Real::from(x), Real::from(y)))
            .to_vec(),
    });
    let (loft, _) = crate::construction::loft(&sections).unwrap();
    let mut staged = ArenaModelBuilder::new();
    loft.append_to_builder(&mut staged).unwrap();
    // A loft also has horizontal seams. Their extra incident edges
    // disqualify them as simple subdivisions of straight generators.
    assert!(!staged.certify_simple_prism_shell(ShellId(0)).unwrap());

    let (mut model, _) =
        crate::construction::extrude(&sections[0].profile, Real::zero(), Real::from(10)).unwrap();
    let z = |v| &model.vertex(v).unwrap().represented_point().unwrap().z;
    let vertical = model
        .edges()
        .filter_map(|(id, edge)| (z(edge.start) != z(edge.end)).then_some(id))
        .collect::<Vec<_>>();
    assert_eq!(vertical.len(), 4);
    for edge in vertical {
        // Splitting keeps the original ID for the lower interval.
        for height in [6, 3, 1] {
            let parameter = (Real::from(height) / Real::from(10)).unwrap();
            model = model.split_edge(edge, parameter.into()).unwrap().0;
        }
    }
    let mut builder = ArenaModelBuilder::new();
    model.append_to_builder(&mut builder).unwrap();
    let faces = &builder.shells[0].faces;
    let cap = |index| {
        builder
            .cap_boundary_use_loops(faces, &[index])
            .unwrap()
            .unwrap()
    };
    let lower = cap(0);
    let upper = cap(1);
    let vertices = |uses: &[Vec<EdgeUseId>]| builder.boundary_loop_vertex_set(uses).unwrap();
    let edges = |uses: &[Vec<EdgeUseId>]| builder.boundary_loop_edge_set(uses).unwrap();
    let a = vertices(&lower);
    let b = vertices(&upper);
    let c = edges(&lower);
    let d = edges(&upper);
    let run = || builder.prism_cross_paths(faces, &a, &b, &c, &d);
    assert!(matches!(
        with_refused_reservation::<PrismCrossPath, _>(0, run),
        Err(BuildError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        )))
    ));
    let paths = run().unwrap().unwrap();
    assert_eq!(paths.len(), 4);
    for path in paths {
        assert_eq!(path.edges.len(), 4);
        assert_eq!(
            path.displacement,
            Vector3::from_xyz(Real::zero(), Real::zero(), Real::from(10))
        );
        for (edge, pair) in path.edges.iter().zip(sections.windows(2)) {
            let edge = builder.edge_ref(*edge).unwrap();
            for (v, s) in [edge.start, edge.end].into_iter().zip(pair) {
                assert_eq!(
                    builder
                        .vertex_ref(v)
                        .unwrap()
                        .represented_point()
                        .unwrap()
                        .z,
                    s.z
                );
            }
        }
    }
}

/// A cap and one adjacent wall have a six-edge boundary after
/// cancellation. Following a third incidence must decline the group.
/// This exercises the directed walk independently of plane grouping.
#[test]
fn prism_storage_boundary() {
    use crate::reservation::with_refused_reservation;
    let (model, _) = crate::construction::extrude(
        &[(0, 0), (2, 0), (2, 1), (0, 1)]
            .map(|(x, y)| crate::Point2::new(Real::from(x), Real::from(y))),
        Real::zero(),
        Real::one(),
    )
    .unwrap();
    let mut builder = ArenaModelBuilder::new();
    model.append_to_builder(&mut builder).unwrap();
    let faces = &builder.shells[0].faces;
    let loops = |group: &[usize]| builder.cap_boundary_use_loops(faces, group);
    assert!(loops(&[]).unwrap().is_none());
    assert!(loops(&[0, 0]).unwrap().is_none());
    assert!(loops(&[0, 0, 0]).unwrap().is_none());
    assert!(loops(&[0, 0, 2]).unwrap().is_none());
    let run = || loops(&[0, 2]);
    let refused = BuildError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted));
    assert_eq!(
        with_refused_reservation::<EdgeUseId, _>(1, run),
        Err(refused.clone())
    );
    assert_eq!(
        with_refused_reservation::<Vec<EdgeUseId>, _>(0, run),
        Err(refused)
    );
    let walks = run().unwrap().unwrap();
    assert_eq!(walks.len(), 1);
    let ring = &walks[0];
    assert_eq!(ring.len(), 6);
    assert_eq!(ring.iter().min(), ring.first());
    let a = builder.face_edge_set(faces[0]).unwrap();
    let b = builder.face_edge_set(faces[2]).unwrap();
    assert_eq!(builder.boundary_loop_edge_set(&walks).unwrap(), &a ^ &b);
    for (this, next) in ring.iter().zip(ring.iter().cycle().skip(1)) {
        assert_eq!(
            builder.directed_vertices(*this).unwrap().1,
            builder.directed_vertices(*next).unwrap().0
        );
    }
}

/// Projection for cavity admission has a narrower contour domain
/// than path extrusion. A circular rim must survive a failed table.
/// An extruded quadratic wall cannot supply a circular or linear rim.
#[test]
fn prism_storage_projection() {
    use crate::reservation::{with_refused_layout, with_refused_reservation};
    let (model, _) = crate::construction::cylinder(Real::from(2), Real::from(4)).unwrap();
    let mut b = ArenaModelBuilder::new();
    model.append_to_builder(&mut b).unwrap();
    let top = b.shells[0].faces[1];
    let area = || b.conic_cap_area(top);
    let failure = BuildError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted));
    assert_eq!(
        with_refused_reservation::<EdgeUseId, _>(0, area),
        Err(failure.clone())
    );
    let expected = Real::from(4) * Real::pi();
    assert!(real_values_equal(&area().unwrap().unwrap(), &expected).unwrap());
    let project = || b.certified_z_prism_shell(ShellId(0));
    assert_eq!(
        with_refused_layout::<Segment2, _>(Some(4), 0, project).unwrap_err(),
        failure
    );
    let prism = project().unwrap().unwrap();
    assert_eq!(prism.z_min, Real::zero());
    assert_eq!(prism.z_max, Real::from(4));
    assert_eq!(prism.dx_dz, Real::zero());
    assert_eq!(prism.dy_dz, Real::zero());
    assert!(real_values_equal(&prism.contour.signed_area().unwrap().unwrap(), &expected).unwrap());
    let p = |x: i32, y: i32| CurvePoint2::new(x.into(), y.into());
    let curve =
        hypercurve::RationalBezier2::try_new(vec![p(2, 0), p(3, 1), p(2, 2)], vec![Real::one(); 3])
            .unwrap();
    let path = CurvePath2::try_new(vec![
        Curve2::try_from(LineSeg2::try_new(p(0, 0), p(2, 0)).unwrap()).unwrap(),
        Curve2::try_from(curve).unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(2, 2), p(0, 2)).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(0, 2), p(0, 0)).unwrap()).unwrap(),
    ])
    .unwrap();
    let (model, solid) =
        crate::construction::extrude_path(&path, Real::zero(), Real::from(3)).unwrap();
    // x=2+2t(1-t), y=2t adds 2/3 to the area of the square.
    assert_eq!(model.solid_volume(solid).unwrap(), Real::from(14));
    let mut b = ArenaModelBuilder::new();
    model.append_to_builder(&mut b).unwrap();
    assert!(matches!(
        b.certified_z_prism_shell(ShellId(0)),
        Err(BuildError::UnsupportedEdgeUseAgreement {
            curve: Curve3Kind::RationalBezier,
            ..
        })
    ));
}
