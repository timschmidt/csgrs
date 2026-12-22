//! Planar shell recognition, pairwise face contacts and material classification.

use crate::reservation::{
    geometry_vec, push_geometry, reserved_geometry_buffer, reserved_geometry_set,
};
use crate::topology::*;

impl Shell {
    /// Try the cheap rays first. Only after four boundary hits, bound retries
    /// using the validated shell's own wires. From an off-boundary point,
    /// directions reaching a straight edge lie in a plane through the origin
    /// (a line suffices for a collinear point). Its nonzero normal annihilates
    /// at most two directions `(1, t, t²)`. With two uses per edge, one more
    /// candidate than the number of uses therefore suffices for straight
    /// shells with decided predicates. Curved trims have no such guarantee.
    pub(in crate::topology) fn planar_ray_directions(
        &self,
        faces: &[Face],
        wires: &[Wire],
    ) -> impl Iterator<Item = Vector3> {
        let initial = [
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            Vector3::from_xyz(Real::one(), Real::from(2), Real::from(4)),
        ];
        let retries = std::iter::once_with(move || {
            self.faces
                .iter()
                .flat_map(|id| faces[id.index()].boundary_wires())
                .map(|id| wires[id.index()].edge_uses.len())
                .sum::<usize>()
        })
        .flat_map(|count| 0..=count)
        .map(|index| {
            let t = Real::from(index as u128 + 3);
            Vector3::from_xyz(Real::one(), t.clone(), &t * &t)
        });
        initial.into_iter().chain(retries)
    }
}

impl ArenaModelBuilder {
    /// Check for canonical plane supports and straight spatial carriers
    /// before testing the cap and wall topology of a translation.
    pub(in crate::topology) fn certify_simple_prism_shell(
        &self,
        shell: ShellId,
    ) -> Result<bool, BuildError> {
        if !self.has_planar_faces_and_straight_edges(shell)? {
            return Ok(false);
        }
        self.certify_translation_shell_topology(shell)
    }

    /// Recognize planar supports and affine line images, including
    /// certified spline encodings. The vertex chords then describe the
    /// complete spatial boundary, independent of the local trim charts.
    pub(super) fn has_planar_faces_and_straight_edges(
        &self,
        shell: ShellId,
    ) -> Result<bool, BuildError> {
        for face_id in &self.shell_ref(shell)?.faces {
            let face = self.face_ref(*face_id)?;
            if self.canonical_prism_plane(face.surface)?.is_none() {
                return Ok(false);
            }
            for wire_id in face.boundary_wires() {
                for edge_use_id in &self.wire_ref(*wire_id)?.edge_uses {
                    let edge = self.edge_ref(self.edge_use_ref(*edge_use_id)?.edge)?;
                    if self.curve_ref(edge.curve)?.canonical_line()?.is_none() {
                        return Ok(false);
                    }
                }
            }
        }
        Ok(true)
    }

    /// Allow extra partition edges on a common planar support when both
    /// uses belong to the candidate. Require compatible wall supports and
    /// the same translation topology as an unpartitioned prism.
    pub(in crate::topology) fn certify_internally_partitioned_prism_shell(
        &self,
        shell: ShellId,
    ) -> Result<bool, BuildError> {
        let faces = &self.shell_ref(shell)?.faces;
        let mut face_set = reserved_geometry_set(faces.len())?;
        face_set.extend(faces.iter().copied());
        for face_id in faces {
            let face = self.face_ref(*face_id)?;
            if self.surface_ref(face.surface)?.kind() != SurfaceKind::Extrusion
                && self.canonical_prism_plane(face.surface)?.is_none()
            {
                return Ok(false);
            }
            for wire in face.boundary_wires() {
                for edge_use in &self.wire_ref(*wire)?.edge_uses {
                    let edge = self.edge_use_ref(*edge_use)?.edge;
                    if matches!(
                        self.curve_ref(self.edge_ref(edge)?.curve)?.kind(),
                        Curve3Kind::Line | Curve3Kind::CircleArc
                    ) {
                        continue;
                    }
                    let incident = &self.edge_uses_by_edge[edge.index()];
                    if incident.len() != 2 {
                        return Ok(false);
                    }
                    let mut support = None::<Surface>;
                    for incident_use in incident {
                        let Some(wire) = self.edge_use_wire[incident_use.index()] else {
                            return Ok(false);
                        };
                        let Some(incident_face) = self.wire_face[wire.index()] else {
                            return Ok(false);
                        };
                        if !face_set.contains(&incident_face) {
                            return Ok(false);
                        }
                        let incident_face = self.face_ref(incident_face)?;
                        let Some(incident_support) =
                            self.canonical_prism_plane(incident_face.surface)?
                        else {
                            return Ok(false);
                        };
                        if let Some(expected) = &support {
                            if !matches!(
                                expected.intersect_surface(&incident_support)?,
                                crate::SurfaceSurfaceIntersection::Coincident
                            ) {
                                return Ok(false);
                            }
                        } else {
                            support = Some(incident_support);
                        }
                    }
                }
            }
        }
        self.certify_translation_shell_topology(shell)
    }

    /// Search the given vertex IDs for a sufficient witness. The ID set
    /// can iterate in any order. A strict comparison without a decision
    /// cannot exclude a later witness. Keep its diagnostic if none wins.
    /// Invalid references, unavailable coordinates and resource stops
    /// propagate immediately.
    pub(in crate::topology) fn any_vertex_proves(
        &self,
        vertices: impl IntoIterator<Item = VertexId>,
        mut test: impl FnMut(&Vertex) -> Result<bool, BuildError>,
    ) -> Result<bool, BuildError> {
        crate::error::any_proved_by(
            vertices.into_iter().map(|id| test(self.vertex_ref(id)?)),
            |err| {
                matches!(
                    err,
                    BuildError::Geometry(GeometryError::PredicateUnresolved { .. })
                )
            },
        )
    }

    /// Recognize single-loop polygonal faces with consistent nonzero
    /// turns apart from collinear runs. Every vertex must lie on or behind
    /// each outward plane. Selected points use their retained linear forms
    /// when independent coordinates are unavailable. A proved outside
    /// vertex rules out this plane even after an undecided side test.
    /// Accumulate the distinct boundary vertices as each face passes
    /// the turn test. A refused insertion stops admission before any
    /// plane can be certified against an incomplete vertex set.
    pub(in crate::topology) fn certify_convex_planar_shell(
        &self,
        shell: ShellId,
    ) -> Result<bool, BuildError> {
        let faces = &self.shell_ref(shell)?.faces;
        let mut vertices = HashSet::new();
        for face_id in faces {
            let face = self.face_ref(*face_id)?;
            if !face.inner().is_empty() {
                return Ok(false);
            }
            let surface = self.surface_ref(face.surface)?;
            if surface.kind() != SurfaceKind::Plane {
                return Ok(false);
            }
            let Some(outer) = face.outer() else {
                return Ok(false);
            };
            let contour = match self.build_wire_contour(outer) {
                Ok(contour) => contour,
                Err(BuildError::Geometry(GeometryError::UnsupportedPcurveContour)) => {
                    return Ok(false);
                }
                Err(error) => return Err(error),
            };
            let mut turn = None;
            for index in 0..contour.segments().len() {
                let first = contour.segments()[index].start();
                let second = contour.segments()[(index + 1) % contour.segments().len()].start();
                let third = contour.segments()[(index + 2) % contour.segments().len()].start();
                if !matches!(contour.segments()[index], Segment2::Line(_)) {
                    return Ok(false);
                }
                let cross = (second.x() - first.x()) * (third.y() - second.y())
                    - (second.y() - first.y()) * (third.x() - second.x());
                let order = decided_model_order(compare_reals(
                    &cross,
                    &Real::zero(),
                    crate::STRICT_PREDICATES,
                ))?;
                if order == std::cmp::Ordering::Equal {
                    continue;
                }
                if turn.is_some_and(|expected| expected != order) {
                    return Ok(false);
                }
                turn = Some(order);
            }
            if turn.is_none() {
                return Ok(false);
            }
            self.include_face_vertices(face, &mut vertices)?;
        }
        for face_id in faces {
            let face = self.face_ref(*face_id)?;
            let surface = self.surface_ref(face.surface)?;
            let origin = surface
                .plane_origin()
                .expect("convex planar certificate prevalidates planes");
            let (u, v) = surface
                .plane_directions()
                .expect("convex planar certificate prevalidates planes");
            let mut normal = u.cross(v);
            if face.orientation == Orientation::Reversed {
                normal = -normal;
            }
            if self.any_vertex_proves(vertices.iter().copied(), |vertex| {
                let point = vertex.point();
                let order = if let Some(point) = point.try_coordinates() {
                    decided_model_order(compare_reals(
                        &normal.dot(&(point - origin)),
                        &Real::zero(),
                        crate::STRICT_PREDICATES,
                    ))?
                } else {
                    point
                        .compare_linear_form(&normal, &normal.dot(&Vector3::from(origin.clone())))?
                };
                Ok(order == std::cmp::Ordering::Greater)
            })? {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Compare all pairs of straight planar faces, including neighbors.
    /// Report an unauthorized overlap or contact as self-intersection.
    /// Return false outside the recognized carriers or plane relations.
    pub(in crate::topology) fn certify_planar_shell_non_self_intersection(
        &self,
        shell: ShellId,
    ) -> Result<bool, BuildError> {
        if !self.is_straight_planar_shell(shell)? {
            return Ok(false);
        }
        let faces = &self.shell_ref(shell)?.faces;

        for first_index in 0..faces.len() {
            for second_index in (first_index + 1)..faces.len() {
                let first_id = faces[first_index];
                let second_id = faces[second_index];
                let first = self.face_ref(first_id)?;
                let second = self.face_ref(second_id)?;
                let first_surface = self.surface_ref(first.surface)?;
                let second_surface = self.surface_ref(second.surface)?;
                match first_surface.intersect_surface(second_surface)? {
                    crate::SurfaceSurfaceIntersection::None => {}
                    crate::SurfaceSurfaceIntersection::Coincident => {
                        let overlaps = self.coincident_planar_faces_conflict(
                            first_id,
                            second_id,
                            first_surface,
                            true,
                        )?;
                        if overlaps {
                            return Err(BuildError::SelfIntersectingSolidShell(shell));
                        }
                    }
                    crate::SurfaceSurfaceIntersection::Line(line) => {
                        let overlaps = self.transverse_planar_face_interiors_overlap(
                            first_id,
                            second_id,
                            &line.point,
                            &line.direction,
                            true,
                        )?;
                        if overlaps {
                            return Err(BuildError::SelfIntersectingSolidShell(shell));
                        }
                    }
                    _ => return Ok(false),
                }
            }
        }
        Ok(true)
    }

    /// Require plane supports and spatial line edges for tests that use
    /// vertex chords as the complete boundary. Propagate invalid references.
    pub(in crate::topology) fn is_straight_planar_shell(
        &self,
        shell: ShellId,
    ) -> Result<bool, BuildError> {
        for face_id in &self.shell_ref(shell)?.faces {
            let face = self.face_ref(*face_id)?;
            if self.surface_ref(face.surface)?.kind() != SurfaceKind::Plane {
                return Ok(false);
            }
            for wire in face.boundary_wires() {
                for edge_use in &self.wire_ref(*wire)?.edge_uses {
                    let edge = self.edge_ref(self.edge_use_ref(*edge_use)?.edge)?;
                    if self.curve_ref(edge.curve)?.kind() != Curve3Kind::Line {
                        return Ok(false);
                    }
                }
            }
        }
        Ok(true)
    }

    /// Use a plane containing the spatial face for chord-based tests.
    /// A tensor plane's axes need not coincide with the pcurve chart.
    fn spatial_plane(
        &self,
        surface: SurfaceId,
    ) -> Result<std::borrow::Cow<'_, Surface>, BuildError> {
        let support = self.surface_ref(surface)?;
        if support.kind() == SurfaceKind::Plane {
            return Ok(std::borrow::Cow::Borrowed(support));
        }
        self.canonical_prism_plane(surface)?
            .map(std::borrow::Cow::Owned)
            .ok_or(GeometryError::UnsupportedIntersection.into())
    }

    /// Check all face pairs across two straight planar shells. Even a
    /// single shared point prevents strict nesting. Unexpected intersection
    /// families count as contact. Unresolved comparisons are build errors.
    pub(in crate::topology) fn planar_shells_contact(
        &self,
        first_shell: ShellId,
        second_shell: ShellId,
    ) -> Result<bool, BuildError> {
        for first_id in &self.shell_ref(first_shell)?.faces {
            for second_id in &self.shell_ref(second_shell)?.faces {
                let first = self.face_ref(*first_id)?;
                let second = self.face_ref(*second_id)?;
                let first_surface = self.spatial_plane(first.surface)?;
                let second_surface = self.spatial_plane(second.surface)?;
                match first_surface.intersect_surface(&second_surface)? {
                    crate::SurfaceSurfaceIntersection::None => {}
                    crate::SurfaceSurfaceIntersection::Coincident => {
                        if self.coincident_planar_faces_conflict(
                            *first_id,
                            *second_id,
                            &first_surface,
                            false,
                        )? {
                            return Ok(true);
                        }
                    }
                    crate::SurfaceSurfaceIntersection::Line(line) => {
                        if self.transverse_planar_face_interiors_overlap(
                            *first_id,
                            *second_id,
                            &line.point,
                            &line.direction,
                            false,
                        )? {
                            return Ok(true);
                        }
                    }
                    _ => return Ok(true),
                }
            }
        }
        Ok(false)
    }

    /// Reject common area in a shared plane frame, then test the edges
    /// for lower-dimensional contact. Within one shell, allow a point at a
    /// shared vertex or an interval on the same topological edge.
    pub(in crate::topology) fn coincident_planar_faces_conflict(
        &self,
        first: FaceId,
        second: FaceId,
        common_surface: &Surface,
        allow_shared_topology: bool,
    ) -> Result<bool, BuildError> {
        let first_region = self.face_region_in_plane_frame(first, common_surface)?;
        let second_region = self.face_region_in_plane_frame(second, common_surface)?;
        let intersection = first_region
            .boolean_region(&second_region, BooleanOp::Intersection)
            .map_err(GeometryError::from)?;
        if !intersection.is_empty() {
            return Ok(true);
        }

        let first_edges = self.face_edge_set(first)?;
        let second_edges = self.face_edge_set(second)?;
        for first_edge_id in &first_edges {
            let first_edge = self.edge_ref(*first_edge_id)?;
            let first_start = self.vertex_ref(first_edge.start)?.represented_point()?;
            let first_end = self.vertex_ref(first_edge.end)?.represented_point()?;
            let first_segment = LineSeg2::try_new(
                project_point_to_surface_plane(first_start, common_surface)?,
                project_point_to_surface_plane(first_end, common_surface)?,
            )
            .map_err(GeometryError::from)?;
            for second_edge_id in &second_edges {
                let second_edge = self.edge_ref(*second_edge_id)?;
                let second_segment = LineSeg2::try_new(
                    project_point_to_surface_plane(
                        self.vertex_ref(second_edge.start)?.represented_point()?,
                        common_surface,
                    )?,
                    project_point_to_surface_plane(
                        self.vertex_ref(second_edge.end)?.represented_point()?,
                        common_surface,
                    )?,
                )
                .map_err(GeometryError::from)?;
                match first_segment
                    .intersect_line(&second_segment)
                    .map_err(GeometryError::from)?
                {
                    LineLineIntersection::None => {}
                    LineLineIntersection::Point { a_param, .. } => {
                        let contact = first_start.clone() + (first_end - first_start) * a_param;
                        if !allow_shared_topology
                            || !self.faces_share_vertex_at(first, second, &contact)?
                        {
                            return Ok(true);
                        }
                    }
                    LineLineIntersection::Overlap { .. } => {
                        if !allow_shared_topology || first_edge_id != second_edge_id {
                            return Ok(true);
                        }
                    }
                    LineLineIntersection::Uncertain { reason } => {
                        return Err(GeometryError::PlanarClassificationUnresolved(reason).into());
                    }
                }
            }
        }
        Ok(false)
    }

    /// Compare the two closed traces along the intersection line.
    /// Within a shell each common interval needs a covering shared edge
    /// and every incident boundary point needs a shared vertex. Between
    /// shells all contact is forbidden.
    pub(in crate::topology) fn transverse_planar_face_interiors_overlap(
        &self,
        first: FaceId,
        second: FaceId,
        point: &Point3,
        direction: &Vector3,
        allow_shared_topology: bool,
    ) -> Result<bool, BuildError> {
        let first_material = self.face_line_material(first, point, direction)?;
        let second_material = self.face_line_material(second, point, direction)?;
        let first_edges = self.face_edge_set(first)?;
        let second_edges = self.face_edge_set(second)?;
        let mut shared = Vec::new();
        for edge in first_edges.intersection(&second_edges) {
            push_geometry(&mut shared, *edge)?;
        }
        for first in &first_material.intervals {
            for second in &second_material.intervals {
                let lower = maximum_real(&first.0, &second.0)?;
                let upper = minimum_real(&first.1, &second.1)?;
                if decided_model_order(compare_reals(&lower, &upper, crate::STRICT_PREDICATES))?
                    != std::cmp::Ordering::Less
                {
                    continue;
                }
                if !allow_shared_topology {
                    return Ok(true);
                }
                let mut covered = false;
                for edge_id in &shared {
                    let edge = self.edge_ref(*edge_id)?;
                    let start = line_parameter(
                        self.vertex_ref(edge.start)?.represented_point()?,
                        point,
                        direction,
                    )?;
                    let end = line_parameter(
                        self.vertex_ref(edge.end)?.represented_point()?,
                        point,
                        direction,
                    )?;
                    let edge_lower = minimum_real(&start, &end)?;
                    let edge_upper = maximum_real(&start, &end)?;
                    if decided_model_order(compare_reals(
                        &edge_lower,
                        &lower,
                        crate::STRICT_PREDICATES,
                    ))? != std::cmp::Ordering::Greater
                        && decided_model_order(compare_reals(
                            &edge_upper,
                            &upper,
                            crate::STRICT_PREDICATES,
                        ))? != std::cmp::Ordering::Less
                    {
                        covered = true;
                        break;
                    }
                }
                if !covered {
                    return Ok(true);
                }
            }
        }
        for contact in &first_material.contacts {
            if parameter_in_line_material(
                contact,
                &second_material.intervals,
                &second_material.contacts,
            )? && (!allow_shared_topology
                || !self.faces_share_vertex_at(
                    first,
                    second,
                    &(point.clone() + direction.clone() * contact),
                )?)
            {
                return Ok(true);
            }
        }
        for contact in &second_material.contacts {
            if parameter_in_line_material(
                contact,
                &first_material.intervals,
                &first_material.contacts,
            )? && (!allow_shared_topology
                || !self.faces_share_vertex_at(
                    first,
                    second,
                    &(point.clone() + direction.clone() * contact),
                )?)
            {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Collect each distinct boundary vertex in arena order. A closed
    /// wire visits every end as the next start. Sorting the IDs before
    /// projection makes the extrema comparisons independent of hash
    /// iteration, including on faces with holes.
    fn projection_vertices(&self, face: &Face) -> Result<Vec<VertexId>, BuildError> {
        let mut count = 0_usize;
        for wire in face.boundary_wires() {
            count = count
                .checked_add(self.wire_ref(*wire)?.edge_uses.len())
                .ok_or(GeometryError::Numeric(hyperreal::Problem::OutOfRange))?;
        }
        let mut vertices = reserved_geometry_buffer(count)?;
        for wire in face.boundary_wires() {
            for &id in &self.wire_ref(*wire)?.edge_uses {
                vertices.push(self.directed_vertices(id)?.0);
            }
        }
        vertices.sort_unstable();
        vertices.dedup();
        Ok(vertices)
    }

    /// Clip a plane intersection line to one straight polygonal face.
    /// Bound the parameter by vertex projections, split at boundary hits
    /// and classify the open intervals at their midpoints. Keep every
    /// boundary cut, including tangencies and ends of coincident spans.
    /// The caller supplies a nonzero direction in the plane and proves
    /// straight edges. A whole surface has no outer polygon. Refused
    /// projection, cut or interval storage discards the whole section.
    pub(in crate::topology) fn face_line_material(
        &self,
        face_id: FaceId,
        point: &Point3,
        direction: &Vector3,
    ) -> Result<FaceLineMaterial, BuildError> {
        let face = self.face_ref(face_id)?;
        if face.outer().is_none() {
            return Err(GeometryError::UnsupportedIntersection.into());
        }
        let vertices = self.projection_vertices(face)?;
        let mut parameters = reserved_geometry_buffer(vertices.len())?;
        for vertex in &vertices {
            parameters.push(line_parameter(
                self.vertex_ref(*vertex)?.represented_point()?,
                point,
                direction,
            )?);
        }
        if parameters.is_empty() {
            return Ok(FaceLineMaterial {
                intervals: Vec::new(),
                contacts: Vec::new(),
            });
        }
        let (lower, upper) = exact_real_min_max(&parameters)?;
        if decided_model_order(compare_reals(&lower, &upper, crate::STRICT_PREDICATES))?
            != std::cmp::Ordering::Less
        {
            return Ok(FaceLineMaterial {
                intervals: Vec::new(),
                contacts: Vec::new(),
            });
        }
        let plane = self.spatial_plane(face.surface)?;
        let surface = plane.as_ref();
        let line_start = point.clone() + direction.clone() * &lower;
        let line_end = point.clone() + direction.clone() * &upper;
        let source = LineSeg2::try_new(
            project_point_to_surface_plane(&line_start, surface)?,
            project_point_to_surface_plane(&line_end, surface)?,
        )
        .map_err(GeometryError::from)?;
        let region = self.face_region_in_plane_frame(face_id, surface)?;
        let mut cuts = geometry_vec([lower.clone(), upper.clone()])?;
        // Intersect the same projected chords used to classify the cuts.
        // A canonical plane can differ from the authored tensor chart.
        let contours = region
            .native_contours_fast_path()
            .map_err(GeometryError::from)?
            .ok_or(GeometryError::UnsupportedIntersection)?;
        for contour in contours
            .material_contours()
            .iter()
            .chain(contours.hole_contours())
        {
            for segment in contour.segments() {
                let Segment2::Line(boundary) = segment else {
                    return Err(GeometryError::UnsupportedIntersection.into());
                };
                match source
                    .intersect_line(boundary)
                    .map_err(GeometryError::from)?
                {
                    LineLineIntersection::None => {}
                    LineLineIntersection::Point { a_param, .. } => {
                        insert_sorted_real(&mut cuts, &(&lower + (&upper - &lower) * a_param))?;
                    }
                    LineLineIntersection::Overlap { a_range, .. } => {
                        for parameter in [a_range.start(), a_range.end()] {
                            insert_sorted_real(
                                &mut cuts,
                                &(&lower + (&upper - &lower) * parameter),
                            )?;
                        }
                    }
                    LineLineIntersection::Uncertain { reason } => {
                        return Err(GeometryError::PlanarClassificationUnresolved(reason).into());
                    }
                }
            }
        }
        let mut contacts = Vec::new();
        for cut in &cuts {
            let contact = point.clone() + direction.clone() * cut;
            let contact = project_point_to_surface_plane(&contact, surface)?;
            match crate::error::classified(region.classify_point(&contact.clone().into()))
                .map_err(GeometryError::from)?
            {
                Classification::Decided(RegionPointLocation::Boundary) => {
                    insert_sorted_real(&mut contacts, cut)?;
                }
                Classification::Decided(
                    RegionPointLocation::Inside | RegionPointLocation::Outside,
                ) => {}
                Classification::Uncertain(reason) => {
                    return Err(GeometryError::PlanarClassificationUnresolved(reason).into());
                }
            }
        }
        let mut intervals = Vec::new();
        for interval in cuts.windows(2) {
            if decided_model_order(compare_reals(
                &interval[0],
                &interval[1],
                crate::STRICT_PREDICATES,
            ))? != std::cmp::Ordering::Less
            {
                continue;
            }
            let midpoint =
                ((&interval[0] + &interval[1]) / Real::from(2)).map_err(GeometryError::Numeric)?;
            let midpoint = point.clone() + direction.clone() * midpoint;
            let midpoint = project_point_to_surface_plane(&midpoint, surface)?;
            match crate::error::classified(region.classify_point(&midpoint.clone().into()))
                .map_err(GeometryError::from)?
            {
                Classification::Decided(
                    RegionPointLocation::Inside | RegionPointLocation::Boundary,
                ) => push_geometry(&mut intervals, (interval[0].clone(), interval[1].clone()))?,
                Classification::Decided(RegionPointLocation::Outside) => {}
                Classification::Uncertain(reason) => {
                    return Err(GeometryError::PlanarClassificationUnresolved(reason).into());
                }
            }
        }
        Ok(FaceLineMaterial {
            intervals,
            contacts,
        })
    }

    /// Check whether a vertex ID common to both face boundaries has
    /// the requested exact image. An undecided point comparison can
    /// defer to another shared ID. Propagate unavailable coordinates.
    pub(in crate::topology) fn faces_share_vertex_at(
        &self,
        first: FaceId,
        second: FaceId,
        point: &Point3,
    ) -> Result<bool, BuildError> {
        let first = self.face_boundary_vertex_set(self.face_ref(first)?)?;
        let second = self.face_boundary_vertex_set(self.face_ref(second)?)?;
        self.any_vertex_proves(first.intersection(&second).copied(), |vertex| {
            points_equal(vertex.represented_point()?, point)
        })
    }

    /// Classify against a closed straight planar shell during construction.
    /// Check coplanar material first, then use parity on a ray missing the
    /// edges. A failed predicate or exhausted direction list stays unresolved.
    pub(crate) fn classify_point_against_planar_shell(
        &self,
        shell: ShellId,
        point: &Point3,
    ) -> Result<SolidPointLocation, BuildError> {
        for face_id in &self.shell_ref(shell)?.faces {
            let face = self.face_ref(*face_id)?;
            let plane = self.spatial_plane(face.surface)?;
            let surface = plane.as_ref();
            if decided_model_order(compare_reals(
                &planar_surface_value(surface, point),
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == std::cmp::Ordering::Equal
            {
                match crate::error::classified(
                    self.face_region_in_plane_frame(*face_id, surface)?
                        .classify_point(&project_point_to_surface_plane(point, surface)?.into()),
                )
                .map_err(GeometryError::from)?
                {
                    Classification::Decided(
                        RegionPointLocation::Inside | RegionPointLocation::Boundary,
                    ) => return Ok(SolidPointLocation::Boundary),
                    Classification::Decided(RegionPointLocation::Outside) => {}
                    Classification::Uncertain(reason) => {
                        return Err(GeometryError::PlanarClassificationUnresolved(reason).into());
                    }
                }
            }
        }

        for direction in self
            .shell_ref(shell)?
            .planar_ray_directions(&self.faces, &self.wires)
        {
            if let Some(location) =
                self.classify_point_against_planar_shell_with_ray(shell, point, &direction)?
            {
                return Ok(location);
            }
        }
        Err(
            GeometryError::PlanarClassificationUnresolved(hypercurve::UncertaintyReason::Boundary)
                .into(),
        )
    }

    /// Count positive transverse crossings of trimmed planes for an
    /// off-boundary point. A hit on a trim asks for another ray via `None`.
    /// Other unresolved classifications stop the proof.
    pub(in crate::topology) fn classify_point_against_planar_shell_with_ray(
        &self,
        shell: ShellId,
        point: &Point3,
        direction: &Vector3,
    ) -> Result<Option<SolidPointLocation>, BuildError> {
        let mut crossings = 0_usize;
        for face_id in &self.shell_ref(shell)?.faces {
            let face = self.face_ref(*face_id)?;
            let plane = self.spatial_plane(face.surface)?;
            let surface = plane.as_ref();
            let (u, v) = surface
                .plane_directions()
                .expect("planar shell classifier prevalidates planes");
            let denominator = u.cross(v).dot(direction);
            if decided_model_order(compare_reals(
                &denominator,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == std::cmp::Ordering::Equal
            {
                continue;
            }
            let parameter = ((-planar_surface_value(surface, point)) / denominator)
                .map_err(GeometryError::Numeric)?;
            if decided_model_order(compare_reals(
                &parameter,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? != std::cmp::Ordering::Greater
            {
                continue;
            }
            let intersection = point.clone() + direction.clone() * parameter;
            match crate::error::classified(
                self.face_region_in_plane_frame(*face_id, surface)?
                    .classify_point(
                        &project_point_to_surface_plane(&intersection, surface)?.into(),
                    ),
            )
            .map_err(GeometryError::from)?
            {
                Classification::Decided(RegionPointLocation::Inside) => crossings += 1,
                Classification::Decided(RegionPointLocation::Outside) => {}
                Classification::Decided(RegionPointLocation::Boundary)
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

    /// Rebuild a straight planar face in a coplanar frame, preserving
    /// the first loop as exterior and subsequent loops as holes. Requires
    /// represented vertices and valid, nondegenerate projected contours.
    /// A whole surface cannot supply an exterior. Reserve segment and
    /// contour arrays before publishing the region.
    pub(in crate::topology) fn face_region_in_plane_frame(
        &self,
        face_id: FaceId,
        frame: &Surface,
    ) -> Result<CurveRegion2, BuildError> {
        let face = self.face_ref(face_id)?;
        let outer = face.outer().ok_or(GeometryError::UnsupportedIntersection)?;
        let project = |id| -> Result<Contour2, BuildError> {
            let wire = self.wire_ref(id)?;
            let mut segments = reserved_geometry_buffer(wire.edge_uses.len())?;
            for edge_use in &wire.edge_uses {
                let (start, end) = self.directed_vertices(*edge_use)?;
                let line = LineSeg2::try_new(
                    project_point_to_surface_plane(
                        self.vertex_ref(start)?.represented_point()?,
                        frame,
                    )?,
                    project_point_to_surface_plane(
                        self.vertex_ref(end)?.represented_point()?,
                        frame,
                    )?,
                )
                .map_err(GeometryError::from)?;
                segments.push(Segment2::Line(line));
            }
            Ok(Contour2::try_new(segments).map_err(GeometryError::from)?)
        };
        let mut holes = reserved_geometry_buffer(face.inner().len())?;
        let exterior = project(outer)?;
        for wire in face.inner() {
            holes.push(project(*wire)?);
        }
        Ok(
            CurveRegion2::try_from_native_contours(geometry_vec([exterior])?, holes)
                .map_err(GeometryError::from)?,
        )
    }

    /// Collect distinct spatial edge IDs from the exterior and every hole.
    /// Reject unknown face, wire or use slots during traversal.
    pub(in crate::topology) fn face_edge_set(
        &self,
        face: FaceId,
    ) -> Result<HashSet<EdgeId>, BuildError> {
        let record = self.face_ref(face)?;
        if record.inner().is_empty()
            && let Some(wire) = record.outer()
        {
            return self.wire_edge_set(wire);
        }
        self.shell_edge_set(&[face])
    }
}
