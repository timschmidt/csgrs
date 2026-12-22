//! Shell connectivity, manifold incidence, material orientation and strict cavity nesting.

use crate::reservation::{
    collect_geometry, geometry_entry, geometry_table, reserved_geometry_buffer,
    reserved_geometry_map,
};
use crate::topology::*;

impl ArenaModelBuilder {
    /// Search the distinct candidate faces through the builder's reverse
    /// incidence. Start at `first` with the nonempty set of other faces.
    /// Remove each face when scheduled. After popping the start, the
    /// frontier needs at most one slot per remaining face. Unbound uses
    /// and faces outside this shell cannot connect two candidates.
    ///
    /// Inspect each edge with more than two uses only once, even when a
    /// sheet revisits it. This bounds work by face incidences plus the
    /// uses of touched edges, including uses outside the candidate set.
    pub(in crate::topology) fn faces_connected(
        &self,
        first: FaceId,
        mut remaining: HashSet<FaceId>,
    ) -> Result<bool, BuildError> {
        let mut frontier = reserved_geometry_buffer(remaining.len())?;
        let mut expanded = HashSet::new();
        frontier.push(first);
        while let Some(face) = frontier.pop() {
            for wire in self.face_ref(face)?.boundary_wires() {
                for &id in &self.wire_ref(*wire)?.edge_uses {
                    let edge = self.edge_use_ref(id)?.edge;
                    let uses = &self.edge_uses_by_edge[edge.index()];
                    if uses.len() > 2 {
                        if expanded.contains(&edge) {
                            continue;
                        }
                        expanded
                            .try_reserve(1)
                            .map_err(|_| GeometryError::Numeric(hyperreal::Problem::Exhausted))?;
                        expanded.insert(edge);
                    }
                    for &other in uses {
                        if other != id
                            && let Some(wire) = self.edge_use_wire[other.index()]
                            && let Some(neighbor) = self.wire_face[wire.index()]
                            && remaining.remove(&neighbor)
                        {
                            if remaining.is_empty() {
                                return Ok(true);
                            }
                            frontier.push(neighbor);
                        }
                    }
                }
            }
        }
        Ok(false)
    }

    /// Require opposite edge pairs and one circular link per incident vertex.
    /// Each directed use represents one outgoing edge end, including the two
    /// distinct ends of a loop. Crossing to the opposite use and following its
    /// wire successor permutes the outgoing ends at the same vertex. A shorter
    /// cycle than the degree identifies a second fan and hence a pinch.
    ///
    /// Uses temporary space linear in shell incidence. No position comparison
    /// can replace vertex identity here. On a pinch, the planar diagnostic
    /// can additionally inspect every face pair for geometric overlap.
    pub(in crate::topology) fn validate_closed_shell(
        &self,
        shell: ShellId,
    ) -> Result<(), BuildError> {
        /// Wire successors of incoming uses, indexed by traversal direction.
        #[derive(Default)]
        struct Corners {
            /// Count every occurrence so duplicate directions cannot hide excess uses.
            count: usize,
            /// One outgoing use per end after orientation validation.
            next: [Option<EdgeUseId>; 2],
        }

        let mut edges = HashMap::<EdgeId, Corners>::new();
        let mut vertices = HashMap::<VertexId, (EdgeUseId, usize)>::new();
        for face in &self.shell_ref(shell)?.faces {
            for wire in self.face_ref(*face)?.boundary_wires() {
                let uses = &self.wire_ref(*wire)?.edge_uses;
                for (i, &id) in uses.iter().enumerate() {
                    let usage = self.edge_use_ref(id)?;
                    let corners = geometry_entry(&mut edges, usage.edge)?.or_default();
                    corners.count += 1;
                    corners.next[usage.direction as usize] = Some(uses[(i + 1) % uses.len()]);
                    let (start, _) = self.directed_vertices(id)?;
                    geometry_entry(&mut vertices, start)?.or_insert((id, 0)).1 += 1;
                }
            }
        }
        for (&edge, corners) in &edges {
            if corners.count != 2 {
                return Err(BuildError::NonManifoldSolidEdge {
                    edge,
                    uses: corners.count,
                });
            }
            if corners.next.contains(&None) {
                return Err(BuildError::InconsistentSolidEdgeOrientation(edge));
            }
        }
        for (vertex, (first, degree)) in vertices {
            let mut current = first;
            for step in 1..=degree {
                let usage = self.edge_use_ref(current)?;
                current = edges[&usage.edge].next[usage.direction.reversed() as usize]
                    .expect("both directions validated");
                if (current == first) != (step == degree) {
                    // A geometric line contact can also split a vertex fan.
                    // Preserve the more specific planar overlap diagnostic
                    // when the shell has both defects.
                    self.certify_planar_shell_non_self_intersection(shell)?;
                    return Err(BuildError::NonManifoldSolidVertex(vertex));
                }
            }
        }
        Ok(())
    }

    /// Require positive material orientation from the applicable family or
    /// signed volume witness. Distinguish collapse from an inward exterior.
    ///
    /// A freshly recognized loft has positive integrated section area in
    /// the reversed lower cap's chart. Its signed volume thus has the sign
    /// of the frame determinant. A fan across a nonplanar bilinear wall
    /// can give either sign depending on the first use of its wire.
    pub(in crate::topology) fn validate_outer_shell_orientation(
        &self,
        shell: ShellId,
        loft: Option<&CertifiedLoftShell>,
    ) -> Result<(), BuildError> {
        let orientation = match loft {
            Some(loft) => decided_model_order(compare_reals(
                &loft.signed_jacobian(),
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))?,
            None => self.shell_orientation(shell)?,
        };
        match orientation {
            std::cmp::Ordering::Greater => Ok(()),
            std::cmp::Ordering::Equal => Err(BuildError::DegenerateShellVolume(shell)),
            std::cmp::Ordering::Less => Err(BuildError::InwardSolidShell(shell)),
        }
    }

    /// Require a negative orientation for a cavity checked by the general
    /// shell witness. A zero witness is degenerate, a positive one outward.
    pub(in crate::topology) fn validate_void_shell_orientation(
        &self,
        shell: ShellId,
    ) -> Result<(), BuildError> {
        match self.shell_orientation(shell)? {
            std::cmp::Ordering::Less => Ok(()),
            std::cmp::Ordering::Equal => Err(BuildError::DegenerateShellVolume(shell)),
            std::cmp::Ordering::Greater => Err(BuildError::OutwardVoidShell(shell)),
        }
    }

    /// Prove that every cavity lies strictly inside the exterior and that
    /// the closed cavities are pairwise disjoint, including their interiors.
    ///
    /// Use center distances for spheres, extremal clearance for a sphere and
    /// one cylinder, and meridian contacts and containment for revolutions
    /// in the same axial frame. Otherwise try straight planar shells or
    /// a single-loop prism containing straight planar cavities.
    /// An unsupported combination or unresolved predicate stops admission.
    /// The pairwise phase can visit every pair of cavities. Reserve one
    /// record per candidate for the sphere and revolution tests. A refused
    /// table stops admission before any shell is claimed. The reservation
    /// excludes profile reconstruction and exact scalar storage.
    pub(in crate::topology) fn validate_void_shell_nesting(
        &self,
        outer: ShellId,
        voids: &[ShellId],
    ) -> Result<(), BuildError> {
        if voids.is_empty() {
            return Ok(());
        }
        if let Some((outer_center, outer_radius)) =
            self.certified_oriented_sphere_shell(outer, Orientation::Forward)?
        {
            let mut sphere_voids = reserved_geometry_buffer(voids.len())?;
            for void_shell in voids {
                let Some((center, radius)) =
                    self.certified_oriented_sphere_shell(*void_shell, Orientation::Reversed)?
                else {
                    sphere_voids.clear();
                    break;
                };
                let clearance = &outer_radius - &radius;
                if decided_model_order(compare_reals(
                    &clearance,
                    &Real::zero(),
                    crate::STRICT_PREDICATES,
                ))? != std::cmp::Ordering::Greater
                    || decided_model_order(compare_reals(
                        &(&center - &outer_center).norm_squared(),
                        &(&clearance * &clearance),
                        crate::STRICT_PREDICATES,
                    ))? != std::cmp::Ordering::Less
                {
                    return Err(BuildError::VoidShellOutside(*void_shell));
                }
                sphere_voids.push((*void_shell, center, radius));
            }
            if sphere_voids.len() == voids.len() {
                for first_index in 0..sphere_voids.len() {
                    for second_index in (first_index + 1)..sphere_voids.len() {
                        let (first_shell, first_center, first_radius) = &sphere_voids[first_index];
                        let (second_shell, second_center, second_radius) =
                            &sphere_voids[second_index];
                        let radius_sum = first_radius + second_radius;
                        if decided_model_order(compare_reals(
                            &(first_center - second_center).norm_squared(),
                            &(&radius_sum * &radius_sum),
                            crate::STRICT_PREDICATES,
                        ))? != std::cmp::Ordering::Greater
                        {
                            return Err(BuildError::IntersectingVoidShells {
                                first: *first_shell,
                                second: *second_shell,
                            });
                        }
                    }
                }
                return Ok(());
            }
            let [void_shell] = voids else {
                return Err(BuildError::UnsupportedSolidShell(voids[0]));
            };
            let Some(cylinder) =
                self.certified_oriented_cylinder_shell(*void_shell, Orientation::Reversed)?
            else {
                return Err(BuildError::UnsupportedSolidShell(*void_shell));
            };
            if !self.sphere_strictly_contains_cylinder(&outer_center, &outer_radius, &cylinder)? {
                return Err(BuildError::VoidShellOutside(*void_shell));
            }
            return Ok(());
        }
        if let Some(cylinder) = self.certified_cylinder_shell(outer)? {
            let [void_shell] = voids else {
                return Err(BuildError::UnsupportedSolidShell(voids[0]));
            };
            let Some((center, radius)) =
                self.certified_oriented_sphere_shell(*void_shell, Orientation::Reversed)?
            else {
                return Err(BuildError::UnsupportedSolidShell(*void_shell));
            };
            if !self.cylinder_strictly_contains_sphere(&cylinder, &center, &radius)? {
                return Err(BuildError::VoidShellOutside(*void_shell));
            }
            return Ok(());
        }
        if let Some(outer_revolution) =
            self.certified_oriented_revolution_shell(outer, Orientation::Forward)?
        {
            let mut revolution_voids = reserved_geometry_buffer(voids.len())?;
            for void_shell in voids {
                let Some(void) =
                    self.certified_oriented_revolution_shell(*void_shell, Orientation::Reversed)?
                else {
                    return Err(BuildError::UnsupportedSolidShell(*void_shell));
                };
                if !points_equal(&outer_revolution.axis_origin, &void.axis_origin)?
                    || !vectors_equal(&outer_revolution.axis, &void.axis)?
                    || outer_revolution.profile.intersects(&void.profile)?
                    || !classification_is_inside(
                        outer_revolution
                            .profile
                            .classify_retained_point(&void.profile.start())?,
                    )?
                {
                    return Err(BuildError::VoidShellOutside(*void_shell));
                }
                revolution_voids.push((*void_shell, void.profile));
            }
            for first_index in 0..revolution_voids.len() {
                for second_index in (first_index + 1)..revolution_voids.len() {
                    let (first_shell, first) = &revolution_voids[first_index];
                    let (second_shell, second) = &revolution_voids[second_index];
                    let boundaries_intersect = first.intersects(second)?;
                    let nested =
                        classification_is_inside(first.classify_retained_point(&second.start())?)?
                            || classification_is_inside(
                                second.classify_retained_point(&first.start())?,
                            )?;
                    if boundaries_intersect || nested {
                        return Err(BuildError::IntersectingVoidShells {
                            first: *first_shell,
                            second: *second_shell,
                        });
                    }
                }
            }
            return Ok(());
        }
        for shell in voids {
            if !self.has_planar_faces_and_straight_edges(*shell)? {
                return Err(BuildError::UnsupportedSolidShell(*shell));
            }
        }
        if self.is_straight_planar_shell(outer)? {
            return self.validate_planar_void_shell_nesting(outer, voids);
        }
        if let Some(prism) = self.certified_z_prism_shell(outer)? {
            for shell in voids {
                if !self.prism_contains_polyhedron(&prism, *shell)? {
                    return Err(BuildError::VoidShellOutside(*shell));
                }
            }
            return self.validate_planar_void_pairs(voids);
        }
        if self.has_planar_faces_and_straight_edges(outer)? {
            return self.validate_planar_void_shell_nesting(outer, voids);
        }
        Err(BuildError::UnsupportedSolidShell(outer))
    }

    /// Visit distinct vertex identities in arena order so that the first
    /// containment witness and the sequence of exact comparisons are
    /// independent of hash iteration. Check storage before sorting.
    fn ordered_shell_vertices(&self, shell: ShellId) -> Result<Vec<VertexId>, BuildError> {
        let mut vertices = geometry_table(self.shell_vertex_set(shell)?.into_iter())?;
        vertices.sort_unstable();
        Ok(vertices)
    }

    /// Test every vertex against the open cap slab and project each
    /// spatial edge parallel to the generators onto the upper cap.
    /// A connected edge graph missing the contour needs one inside
    /// witness. Each projected face lies inside too, since the cap is
    /// a simple disk without holes. The same holds for the enclosed
    /// volume by taking intervals along the generators. A collapsed
    /// projection contributes only its already connected endpoint.
    /// Reserve one image per distinct vertex and check the edge list
    /// before testing contacts in arena order. Neither storage failure
    /// establishes that the cavity lies outside.
    fn prism_contains_polyhedron(
        &self,
        prism: &CertifiedZPrismShell,
        shell: ShellId,
    ) -> Result<bool, BuildError> {
        let vertices = self.ordered_shell_vertices(shell)?;
        let mut projected = reserved_geometry_map(vertices.len())?;
        for vertex in vertices {
            let point = self.vertex_ref(vertex)?.represented_point()?;
            if decided_model_order(compare_reals(
                &prism.z_min,
                &point.z,
                crate::STRICT_PREDICATES,
            ))? != std::cmp::Ordering::Less
                || decided_model_order(compare_reals(
                    &point.z,
                    &prism.z_max,
                    crate::STRICT_PREDICATES,
                ))? != std::cmp::Ordering::Less
            {
                return Ok(false);
            }
            let height = &prism.z_max - &point.z;
            let image = CurvePoint2::new(
                &point.x + &height * &prism.dx_dz,
                &point.y + height * &prism.dy_dz,
            );
            if projected.is_empty()
                && !classification_is_inside(
                    crate::error::classified(prism.contour.classify_point(&image))
                        .map_err(GeometryError::from)?,
                )?
            {
                return Ok(false);
            }
            projected.insert(vertex, image);
        }
        if projected.is_empty() {
            return Err(BuildError::EmptyShell);
        }
        let mut edges = geometry_table(
            self.shell_edge_set(&self.shell_ref(shell)?.faces)?
                .into_iter(),
        )?;
        edges.sort_unstable();
        for id in edges {
            let edge = self.edge_ref(id)?;
            let (a, b) = (&projected[&edge.start], &projected[&edge.end]);
            if curve_points_equal(a, b)? {
                continue;
            }
            let line = Segment2::Line(
                LineSeg2::try_new(a.clone(), b.clone()).map_err(GeometryError::from)?,
            );
            for segment in prism.contour.segments() {
                if !super::axial_shell::only_contacts_at(&line, segment, &[])? {
                    return Ok(false);
                }
            }
        }
        Ok(true)
    }

    /// For straight planar shells exclude every outer-to-cavity contact
    /// and classify all cavity vertices. Reject touching, crossing or nested
    /// cavities by pairwise contact and reciprocal containment tests.
    pub(in crate::topology) fn validate_planar_void_shell_nesting(
        &self,
        outer: ShellId,
        voids: &[ShellId],
    ) -> Result<(), BuildError> {
        for void_shell in voids {
            if self.planar_shells_contact(outer, *void_shell)? {
                return Err(BuildError::VoidShellOutside(*void_shell));
            }
            for vertex in self.ordered_shell_vertices(*void_shell)? {
                if self.classify_point_against_planar_shell(
                    outer,
                    self.vertex_ref(vertex)?.represented_point()?,
                )? != SolidPointLocation::Inside
                {
                    return Err(BuildError::VoidShellOutside(*void_shell));
                }
            }
        }
        self.validate_planar_void_pairs(voids)
    }

    /// Bound a straight planar cavity by its vertex extrema. Restrict
    /// this optional filter to stored rationals so it cannot require
    /// ordering unrelated algebraic coordinates before the contact test.
    fn planar_cavity_bounds(&self, shell: ShellId) -> Result<Option<Aabb>, BuildError> {
        let mut bounds = None;
        for vertex in self.ordered_shell_vertices(shell)? {
            let Some(point) = self.vertex_ref(vertex)?.point().try_coordinates() else {
                return Ok(None);
            };
            if !(point.x.is_rational() && point.y.is_rational() && point.z.is_rational()) {
                return Ok(None);
            }
            union_point_bounds(&mut bounds, point, point)?;
        }
        Ok(bounds.map(|(min, max)| Aabb::new(min, max)))
    }

    /// Exclude shared boundary points and either direction of enclosure
    /// in space, including crossings between disjoint cap levels.
    /// Only strict box separation can skip a pair. Touching, overlapping
    /// or unavailable boxes leave the complete face proof in force.
    /// A missing rational box is a valid entry. Failure to reserve
    /// the box table or a vertex list aborts the entire proof.
    fn validate_planar_void_pairs(&self, voids: &[ShellId]) -> Result<(), BuildError> {
        if voids.len() < 2 {
            return Ok(());
        }
        let bounds = collect_geometry(voids.iter().map(|shell| self.planar_cavity_bounds(*shell)))?;
        for first_index in 0..voids.len() {
            for second_index in (first_index + 1)..voids.len() {
                if let (Some(a), Some(b)) = (&bounds[first_index], &bounds[second_index])
                    && matches!(
                        hyperlimit::ordered_aabb3s_intersect(
                            &a.mins,
                            &a.maxs,
                            &b.mins,
                            &b.maxs,
                            crate::STRICT_PREDICATES
                        ),
                        PredicateOutcome::Decided { value: false, .. }
                    )
                {
                    continue;
                }
                let first = voids[first_index];
                let second = voids[second_index];
                if self.planar_shells_contact(first, second)?
                    || self.planar_shell_contains_vertex(first, second)?
                    || self.planar_shell_contains_vertex(second, first)?
                {
                    return Err(BuildError::IntersectingVoidShells { first, second });
                }
            }
        }
        Ok(())
    }

    /// After contact exclusion, test the lowest-ID vertex of a connected
    /// candidate against the container. Count a boundary hit as containment
    /// for rejection. Missing vertices and unresolved locations are errors.
    pub(in crate::topology) fn planar_shell_contains_vertex(
        &self,
        container: ShellId,
        candidate: ShellId,
    ) -> Result<bool, BuildError> {
        let vertex = self
            .shell_vertex_set(candidate)?
            .into_iter()
            .min()
            .ok_or(BuildError::EmptyShell)?;
        Ok(self.classify_point_against_planar_shell(
            container,
            self.vertex_ref(vertex)?.represented_point()?,
        )? != SolidPointLocation::Outside)
    }
}
