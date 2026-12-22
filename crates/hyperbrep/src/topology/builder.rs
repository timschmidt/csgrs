//! Stage exact geometry and incidence in dependency order, then publish an immutable revision.

use crate::reservation::{
    collect_geometry, push_geometry, reserve_geometry_slot, reserved_geometry_buffer,
    reserved_geometry_set,
};
use crate::topology::*;

/// Turn a refused commit buffer into a single validation finding.
/// No provisional arena is exposed to the caller.
fn storage_report(error: GeometryError) -> ValidationReport {
    single_validation_error(error.into())
}

/// Materialize a fixed table after checking the entire output layout.
/// The iterator supplies exactly one record per slot in arena order.
fn commit_table<T>(records: impl ExactSizeIterator<Item = T>) -> Result<Vec<T>, ValidationReport> {
    let mut values = reserved_geometry_buffer(records.len()).map_err(storage_report)?;
    values.extend(records);
    Ok(values)
}

/// Remove the optional staging layer only after the complete orphan
/// check. Keep every owner at the index of the entity that refers to it.
fn commit_owners<T>(owners: Vec<Option<T>>) -> Result<Vec<T>, ValidationReport> {
    commit_table(
        owners
            .into_iter()
            .map(|owner| owner.expect("all owners checked before commit")),
    )
}

impl ArenaModelBuilder {
    /// Constructs an empty model builder.
    pub fn new() -> Self {
        Self::default()
    }

    /// Stage a fresh vertex, preserving the selected point even if it has
    /// no scalar coordinates. Equal points receive distinct IDs. Reserve
    /// both the point and its empty adjacency list before issuing the ID.
    pub fn vertex(&mut self, point: GeometricPoint3) -> Result<VertexId, BuildError> {
        crate::context::strict(|| {
            let id = VertexId::from_index(self.vertices.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Vertex))?;
            reserve_geometry_slot(&mut self.vertices)?;
            reserve_geometry_slot(&mut self.vertex_edges)?;
            self.vertices.push(Vertex { point });
            self.vertex_edges.push(Vec::new());
            Ok(id)
        })
    }

    /// Retain the spatial carrier independently of any edge trim.
    /// A refused slot leaves the next curve ID available.
    pub fn curve(&mut self, curve: Curve3) -> Result<Curve3Id, BuildError> {
        crate::context::strict(|| {
            let id = Curve3Id::from_index(self.curves.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Curve3))?;
            push_geometry(&mut self.curves, curve)?;
            Ok(id)
        })
    }

    /// Retain the chart curve for later image validation. A refused
    /// slot consumes no ID and leaves existing bindings intact.
    pub fn pcurve(&mut self, pcurve: Pcurve) -> Result<PcurveId, BuildError> {
        crate::context::strict(|| {
            let id = PcurveId::from_index(self.pcurves.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Pcurve))?;
            push_geometry(&mut self.pcurves, pcurve)?;
            Ok(id)
        })
    }

    /// Retain the parameterized support independently of its face trims.
    /// A refused slot leaves the next surface ID available.
    pub fn surface(&mut self, surface: Surface) -> Result<SurfaceId, BuildError> {
        crate::context::strict(|| {
            let id = SurfaceId::from_index(self.surfaces.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Surface))?;
            push_geometry(&mut self.surfaces, surface)?;
            Ok(id)
        })
    }

    /// Check the carrier at both trim parameters before staging the edge.
    /// A single vertex can occupy both ends only for one full period of a
    /// recognized regular angular curve. A storage refusal leaves both
    /// endpoint lists unchanged.
    pub fn edge(
        &mut self,
        start: VertexId,
        end: VertexId,
        curve: Curve3Id,
        domain: ParameterRange,
    ) -> Result<EdgeId, BuildError> {
        crate::context::strict(|| {
            self.edge_with_endpoint_certificate(start, end, curve, domain, false)
        })
    }

    /// Stage an edge and register it once at each distinct endpoint.
    /// Only an existing proof for these vertices, carrier and trim permits
    /// skipping endpoint evaluation. References and loop periods are always
    /// checked. Unknown carriers for closed edges fail explicitly. Reserve
    /// the record, use list and distinct endpoint links before appending.
    pub(crate) fn edge_with_endpoint_certificate(
        &mut self,
        start: VertexId,
        end: VertexId,
        curve: Curve3Id,
        domain: ParameterRange,
        endpoint_certificate: bool,
    ) -> Result<EdgeId, BuildError> {
        let start_point = self.vertex_ref(start)?.point();
        let end_point = self.vertex_ref(end)?.point();
        let curve_ref = self.curve_ref(curve)?;
        if start == end {
            // A shared endpoint is valid topology for one complete, regular
            // periodic curve. Restrict admission to carriers whose positive
            // radii and independent axes already prove regularity and whose
            // exact parameter period is known. Endpoint agreement alone would
            // also admit constant or self-intersecting spline carriers.
            if !curve_ref.has_regular_angular_period() {
                return Err(BuildError::UnsupportedClosedEdge(curve_ref.kind()));
            }
            require_real_equal(
                &(domain.represented_end()? - domain.represented_start()?),
                &Real::tau(),
                BuildError::ClosedEdgePeriodMismatch,
            )?;
        }
        if !endpoint_certificate {
            require_curve_point_at_parameter(
                curve_ref,
                domain.start(),
                start_point,
                BuildError::EdgeEndpointMismatch {
                    endpoint: Endpoint::Start,
                },
            )?;
            require_curve_point_at_parameter(
                curve_ref,
                domain.end(),
                end_point,
                BuildError::EdgeEndpointMismatch {
                    endpoint: Endpoint::End,
                },
            )?;
        }

        let id = EdgeId::from_index(self.edges.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Edge))?;
        reserve_geometry_slot(&mut self.edges)?;
        reserve_geometry_slot(&mut self.edge_uses_by_edge)?;
        reserve_geometry_slot(&mut self.vertex_edges[start.index()])?;
        if end != start {
            reserve_geometry_slot(&mut self.vertex_edges[end.index()])?;
        }
        self.edges.push(Edge {
            start,
            end,
            curve,
            domain,
            endpoint_certificate,
        });
        self.vertex_edges[start.index()].push(id);
        if end != start {
            self.vertex_edges[end.index()].push(id);
        }
        self.edge_uses_by_edge.push(Vec::new());
        Ok(id)
    }

    /// Bind a pcurve and parameter map to a directed edge occurrence.
    /// A later face supplies the support needed to check image agreement.
    /// A storage refusal leaves the edge's use list unchanged.
    pub fn edge_use(
        &mut self,
        edge: EdgeId,
        direction: Direction,
        pcurve: PcurveId,
        parameter_correspondence: ParameterCorrespondence,
    ) -> Result<EdgeUseId, BuildError> {
        crate::context::strict(|| {
            self.edge_use_with_image_certificate(
                edge,
                direction,
                pcurve,
                parameter_correspondence,
                false,
            )
        })
    }

    /// Register the use in reverse incidence and leave its wire unset.
    /// An inherited proof must cover the complete image under the same
    /// surface and parameter correspondence. Both IDs must already resolve.
    /// Reserve all three slots before changing any of the lists.
    pub(crate) fn edge_use_with_image_certificate(
        &mut self,
        edge: EdgeId,
        direction: Direction,
        pcurve: PcurveId,
        parameter_correspondence: ParameterCorrespondence,
        image_certificate: bool,
    ) -> Result<EdgeUseId, BuildError> {
        self.edge_ref(edge)?;
        self.pcurve_ref(pcurve)?;
        let id = EdgeUseId::from_index(self.edge_uses.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::EdgeUse))?;
        reserve_geometry_slot(&mut self.edge_uses)?;
        reserve_geometry_slot(&mut self.edge_use_wire)?;
        reserve_geometry_slot(&mut self.edge_uses_by_edge[edge.index()])?;
        self.edge_uses.push(EdgeUse {
            edge,
            direction,
            pcurve,
            parameter_correspondence,
            image_certificate,
        });
        self.edge_uses_by_edge[edge.index()].push(id);
        self.edge_use_wire.push(None);
        Ok(id)
    }

    /// Claim a nonempty cycle of distinct unowned uses joined by vertex
    /// identity. Defer geometric checks to the supporting face.
    pub fn wire(&mut self, edge_uses: Vec<EdgeUseId>) -> Result<WireId, BuildError> {
        crate::context::strict(|| self.wire_with_simplicity_certificate(edge_uses, false))
    }

    /// Reuse the next start at each internal joint of a proven cycle.
    /// Keep the final endpoint in its original chart. The caller has
    /// checked the use IDs and must know each joint coincides in UV.
    /// A mixed cycle or any shared pcurve keeps all its original carriers.
    /// Validate every chord before replacing the first one.
    fn join_certified_lines(&mut self, uses: &[EdgeUseId]) -> Result<(), BuildError> {
        let pcurve = |id: &EdgeUseId| self.edge_uses[id.index()].pcurve;
        for id in uses {
            if self.pcurve_ref(pcurve(id))?.line_segment().is_none() {
                return Ok(());
            }
        }
        for id in uses {
            let key = pcurve(id);
            if self
                .edge_uses
                .iter()
                .filter(|usage| usage.pcurve == key)
                .nth(1)
                .is_some()
            {
                return Ok(());
            }
        }

        let line = |id: &EdgeUseId| {
            self.pcurves[pcurve(id).index()]
                .line_segment()
                .expect("checked line")
        };
        let mut joined = reserved_geometry_buffer(uses.len())?;
        for (index, id) in uses.iter().enumerate() {
            let current = line(id);
            let end = uses
                .get(index + 1)
                .map_or_else(|| current.end(), |next| line(next).start());
            let segment = LineSeg2::try_new(current.start().clone(), end.clone())
                .map_err(GeometryError::from)?;
            joined.push(Pcurve::new(Curve2::from(segment)));
        }
        for (id, replacement) in uses.iter().zip(joined) {
            self.pcurves[pcurve(id).index()] = replacement;
        }
        Ok(())
    }

    /// Check ownership and directed connectivity even for a proven loop.
    /// A trusted caller must establish the chart orientation and simplicity
    /// and, for an outer loop, nesting of its holes. Joining unshared
    /// line pcurves relies on a proof of coincident chart endpoints.
    /// Storage or line construction failure leaves the original chart
    /// curves intact and every candidate use unclaimed.
    pub(crate) fn wire_with_simplicity_certificate(
        &mut self,
        edge_uses: Vec<EdgeUseId>,
        simplicity_certificate: bool,
    ) -> Result<WireId, BuildError> {
        if edge_uses.is_empty() {
            return Err(BuildError::EmptyWire);
        }
        let mut unique = reserved_geometry_set(edge_uses.len())?;
        for edge_use in &edge_uses {
            self.edge_use_ref(*edge_use)?;
            if !unique.insert(*edge_use) {
                return Err(BuildError::DuplicateEdgeUse(*edge_use));
            }
            if self.edge_use_wire[edge_use.index()].is_some() {
                return Err(BuildError::EdgeUseAlreadyOwned(*edge_use));
            }
        }
        drop(unique);
        for (index, pair) in edge_uses.windows(2).enumerate() {
            let (_, first_end) = self.directed_vertices(pair[0])?;
            let (second_start, _) = self.directed_vertices(pair[1])?;
            if first_end != second_start {
                return Err(BuildError::DisconnectedWire { at: index });
            }
        }
        let (first_start, _) = self.directed_vertices(edge_uses[0])?;
        let (_, last_end) = self.directed_vertices(*edge_uses.last().expect("nonempty wire"))?;
        if first_start != last_end {
            return Err(BuildError::OpenWire);
        }

        let id = WireId::from_index(self.wires.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Wire))?;
        reserve_geometry_slot(&mut self.wires)?;
        reserve_geometry_slot(&mut self.wire_face)?;
        if simplicity_certificate {
            self.join_certified_lines(&edge_uses)?;
        }

        for edge_use in &edge_uses {
            self.edge_use_wire[edge_use.index()] = Some(id);
        }
        self.wires.push(Wire {
            edge_uses,
            simplicity_certificate,
        });
        self.wire_face.push(None);
        Ok(id)
    }

    /// Bind unowned loops to the support and check complete image agreement.
    /// Validate spherical latitude trims or ordinary chart loops, including
    /// orientation and hole placement unless already certified. Commit the
    /// wire owners only after all checks succeed.
    pub fn face(
        &mut self,
        surface: SurfaceId,
        orientation: Orientation,
        outer: WireId,
        inner: Vec<WireId>,
    ) -> Result<FaceId, BuildError> {
        crate::context::strict(|| {
            let spherical = self.surface_ref(surface)?.kind() == SurfaceKind::Sphere;
            self.wire_ref(outer)?;
            let wires = std::iter::once(&outer).chain(&inner);
            let mut unique = reserved_geometry_set(inner.len())?;
            for (index, wire) in wires.clone().enumerate() {
                self.wire_ref(*wire)?;
                if index != 0 && (*wire == outer || !unique.insert(*wire)) {
                    return Err(BuildError::DuplicateWire(*wire));
                }
                if self.wire_face[wire.index()].is_some() {
                    return Err(BuildError::WireAlreadyOwned(*wire));
                }
                self.validate_wire_image(*wire, surface)?;
            }
            self.validate_retained_revolution_chart(wires.clone().copied(), surface)?;
            if spherical {
                if inner.len() > 1 {
                    return Err(BuildError::UnsupportedSphericalTrim(outer));
                }
                if let Some(upper_wire) = inner.first() {
                    self.validate_spherical_trim(outer)?;
                    self.validate_spherical_trim(*upper_wire)?;
                    let (lower_latitude, lower_direction) =
                        self.spherical_trim_coordinates(outer)?;
                    let (upper_latitude, upper_direction) =
                        self.spherical_trim_coordinates(*upper_wire)?;
                    let expected_lower = match orientation {
                        Orientation::Forward => std::cmp::Ordering::Greater,
                        Orientation::Reversed => std::cmp::Ordering::Less,
                    };
                    if decided_model_order(compare_reals(
                        &lower_latitude,
                        &upper_latitude,
                        crate::STRICT_PREDICATES,
                    ))? != std::cmp::Ordering::Less
                        || lower_direction != expected_lower
                        || upper_direction == expected_lower
                    {
                        return Err(BuildError::InvalidSphericalTrim(outer));
                    }
                } else {
                    match self.validate_spherical_trim(outer) {
                        Ok(_) => {}
                        Err(BuildError::UnsupportedSphericalTrim(_)) => {
                            self.validate_wire_simplicity(outer)?;
                            self.validate_wire_orientation(outer, orientation, true, surface)?;
                        }
                        Err(error) => return Err(error),
                    }
                }
            } else {
                for wire in wires {
                    if !self.wire_ref(*wire)?.simplicity_certificate {
                        self.validate_wire_simplicity(*wire)?;
                    }
                }
                let outer_certified = self.wire_ref(outer)?.simplicity_certificate;
                if !outer_certified {
                    self.validate_wire_orientation(outer, orientation, true, surface)?;
                }
                for wire in &inner {
                    if !self.wire_ref(*wire)?.simplicity_certificate {
                        self.validate_wire_orientation(*wire, orientation, false, surface)?;
                    }
                }
                if !outer_certified {
                    self.validate_wire_nesting(outer, &inner)?;
                }
            }

            self.insert_face(Face {
                surface,
                orientation,
                boundary: FaceBoundary::Trimmed { outer, inner },
            })
        })
    }

    /// Reserve both tables before claiming the verified boundary. A
    /// refusal can increase capacity but leaves every wire available
    /// and does not consume a face ID. Whole surfaces claim no wires.
    fn insert_face(&mut self, face: Face) -> Result<FaceId, BuildError> {
        let id = FaceId::from_index(self.faces.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Face))?;
        reserve_geometry_slot(&mut self.faces)?;
        reserve_geometry_slot(&mut self.face_shell)?;
        for wire in face.boundary_wires() {
            self.wire_face[wire.index()] = Some(id);
        }
        self.faces.push(face);
        self.face_shell.push(None);
        Ok(id)
    }

    /// Adds the complete closed support surface as one boundaryless face.
    ///
    /// This is currently defined for spheres. It represents the closed
    /// geometric carrier directly instead of inventing seam edges or
    /// zero-length pole topology.
    pub fn whole_face(
        &mut self,
        surface: SurfaceId,
        orientation: Orientation,
    ) -> Result<FaceId, BuildError> {
        crate::context::strict(|| {
            let support = self.surface_ref(surface)?;
            if support.kind() != SurfaceKind::Sphere {
                return Err(BuildError::UnsupportedWholeSurface(support.kind()));
            }
            self.insert_face(Face {
                surface,
                orientation,
                boundary: FaceBoundary::WholeSurface,
            })
        })
    }

    /// Require a nonempty collection of distinct unowned faces connected
    /// through shared edges. A sheet needs no closed-volume certificate.
    /// Check both arena slots before binding a face. Preserve the caller's
    /// face order even when connectivity visits the faces out of order.
    pub fn shell(&mut self, faces: Vec<FaceId>) -> Result<ShellId, BuildError> {
        crate::context::strict(|| {
            let (&first, rest) = faces.split_first().ok_or(BuildError::EmptyShell)?;
            let mut remaining = reserved_geometry_set(rest.len())?;
            for (index, face) in faces.iter().enumerate() {
                self.face_ref(*face)?;
                if index != 0 && (*face == first || !remaining.insert(*face)) {
                    return Err(BuildError::DuplicateFace(*face));
                }
                if self.face_shell[face.index()].is_some() {
                    return Err(BuildError::FaceAlreadyOwned(*face));
                }
            }
            if !remaining.is_empty() && !self.faces_connected(first, remaining)? {
                return Err(BuildError::DisconnectedShell);
            }

            let id = ShellId::from_index(self.shells.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Shell))?;
            reserve_geometry_slot(&mut self.shells)?;
            reserve_geometry_slot(&mut self.shell_solid)?;
            for face in &faces {
                self.face_shell[face.index()] = Some(id);
            }
            self.shells.push(Shell { faces });
            self.shell_solid.push(None);
            Ok(id)
        })
    }

    /// Certify one outward shell and any strictly nested inward cavities.
    /// Require distinct unowned shells, paired edge uses and circular vertex
    /// links before testing the available geometric families. Reject touching
    /// or nested cavities. Only after every check succeeds, claim the shells
    /// and retain the applicable whole-solid proofs. Unsupported families
    /// and unresolved comparisons remain separate errors.
    pub fn solid(&mut self, outer: ShellId, voids: Vec<ShellId>) -> Result<SolidId, BuildError> {
        crate::context::strict(|| {
            self.check_solid_shells(outer, &voids)?;
            let candidate = Solid { outer, voids };
            let voids = &candidate.voids;
            let sphere = self.certified_sphere_solid(&candidate)?;
            let sphere_pair = self.certified_sphere_pair_shell(outer)?;
            let revolution = self.certified_revolution_shell(outer)?;
            let cylinder = self.certified_cylinder_solid(&candidate)?;
            let cone_frustum = self.certified_cone_frustum_shell(outer)?;
            let torus = self.certified_torus_shell(outer)?;
            let analytic_closed = sphere.is_some()
                || sphere_pair.is_some()
                || revolution.is_some()
                || cylinder.is_some()
                || cone_frustum.is_some()
                || torus.is_some();
            let simple_prism = if analytic_closed {
                false
            } else {
                self.certify_simple_prism_shell(outer)?
                    || self.certify_internally_partitioned_prism_shell(outer)?
            };
            let line_arc_prism = if analytic_closed || simple_prism {
                false
            } else {
                self.certify_curved_prism_shell(outer)?
            };
            let curve_sweep = if analytic_closed || simple_prism || line_arc_prism {
                None
            } else {
                self.certified_curve_sweep_shell(outer)?
            };
            let loft = if analytic_closed || simple_prism || line_arc_prism || curve_sweep.is_some()
            {
                None
            } else {
                self.certified_loft_shell(outer)?
            };
            let convex_planar = if analytic_closed
                || simple_prism
                || line_arc_prism
                || curve_sweep.is_some()
                || loft.is_some()
            {
                false
            } else {
                self.certify_convex_planar_shell(outer)?
                    || self.certify_partitioned_convex_planar_shell(outer)?
            };
            let general_planar = if analytic_closed
                || simple_prism
                || line_arc_prism
                || curve_sweep.is_some()
                || loft.is_some()
                || convex_planar
            {
                false
            } else {
                self.certify_planar_shell_non_self_intersection(outer)?
            };
            let axial = if !analytic_closed
                && !simple_prism
                && !line_arc_prism
                && curve_sweep.is_none()
                && loft.is_none()
                && !convex_planar
                && !general_planar
                && voids.is_empty()
            {
                self.certified_axial_shell(outer)?
            } else {
                None
            };
            let tensor_graph = if analytic_closed
                || simple_prism
                || line_arc_prism
                || cone_frustum.is_some()
                || torus.is_some()
                || curve_sweep.is_some()
                || loft.is_some()
                || convex_planar
                || general_planar
                || axial.is_some()
                || !voids.is_empty()
            {
                None
            } else {
                self.certified_tensor_graph_shell(outer, Orientation::Forward)?
            };
            // A sweep advances from its reversed base with positive
            // section determinant. A graph rises from its base and
            // every top faces away from it. Both proofs establish
            // orientation even when all edges lie in one plane.
            if !analytic_closed
                && axial.is_none()
                && curve_sweep.is_none()
                && tensor_graph.is_none()
            {
                self.validate_outer_shell_orientation(outer, loft.as_ref())?;
            }
            if !analytic_closed
                && !simple_prism
                && !line_arc_prism
                && cone_frustum.is_none()
                && torus.is_none()
                && curve_sweep.is_none()
                && loft.is_none()
                && !convex_planar
                && !general_planar
                && axial.is_none()
                && tensor_graph.is_none()
            {
                return Err(BuildError::UnsupportedSolidShell(outer));
            }
            for void_shell in voids {
                let sphere_void = self
                    .certified_oriented_sphere_shell(*void_shell, Orientation::Reversed)?
                    .is_some();
                let revolution_void = self
                    .certified_oriented_revolution_shell(*void_shell, Orientation::Reversed)?
                    .is_some();
                let cylinder_void = self
                    .certified_oriented_cylinder_shell(*void_shell, Orientation::Reversed)?
                    .is_some();
                if !sphere_void && !revolution_void && !cylinder_void {
                    self.validate_void_shell_orientation(*void_shell)?;
                }
                let simple_prism_void = if sphere_void || revolution_void || cylinder_void {
                    false
                } else {
                    self.certify_simple_prism_shell(*void_shell)?
                };
                let general_planar_void =
                    if sphere_void || revolution_void || cylinder_void || simple_prism_void {
                        false
                    } else {
                        self.certify_planar_shell_non_self_intersection(*void_shell)?
                    };
                if !sphere_void
                    && !revolution_void
                    && !cylinder_void
                    && !simple_prism_void
                    && !general_planar_void
                {
                    return Err(BuildError::UnsupportedSolidShell(*void_shell));
                }
            }
            self.validate_void_shell_nesting(outer, voids)?;

            // Only whole-solid proofs cover cavities. Outer-shell facts
            // alone cannot justify reusing a measurement after subtraction.
            let proofs = BuilderSolidCertificates::Admitted(CertifiedSolid {
                cylinder,
                sphere,
                sphere_pair: if voids.is_empty() { sphere_pair } else { None },
                cone_frustum: if voids.is_empty() { cone_frustum } else { None },
                torus: if voids.is_empty() { torus } else { None },
                revolution: if voids.is_empty() { revolution } else { None },
                loft: if voids.is_empty() { loft } else { None },
                curve_sweep: if voids.is_empty() { curve_sweep } else { None },
                prism: None,
                axial,
                tensor_graph,
            });
            self.insert_solid(candidate, proofs)
        })
    }

    /// Transfer a proved solid or stage an authoritative prism construction.
    /// The caller supplies embedding, orientation and cavity evidence for
    /// this exact boundary. Recheck shell identity, ownership and manifold
    /// incidence before retaining the complete family record for commit.
    pub(in crate::topology) fn solid_with_retained_certificate(
        &mut self,
        outer: ShellId,
        voids: Vec<ShellId>,
        certificate: CertifiedSolid,
    ) -> Result<SolidId, BuildError> {
        self.check_solid_shells(outer, &voids)?;
        self.insert_solid(
            Solid { outer, voids },
            BuilderSolidCertificates::Transferred(certificate),
        )
    }

    /// Visit the exterior before the cavities. Check each reference,
    /// uniqueness, ownership and closed incidence in that order for both
    /// fresh admission and proof transfer. Only cavities need a set.
    fn check_solid_shells(&self, outer: ShellId, voids: &[ShellId]) -> Result<(), BuildError> {
        self.shell_ref(outer)?;
        let mut unique = reserved_geometry_set(voids.len())?;
        for (index, &shell) in std::iter::once(&outer).chain(voids).enumerate() {
            self.shell_ref(shell)?;
            if index != 0 && (shell == outer || !unique.insert(shell)) {
                return Err(BuildError::DuplicateShell(shell));
            }
            if self.shell_solid[shell.index()].is_some() {
                return Err(BuildError::ShellAlreadyOwned(shell));
            }
            self.validate_closed_shell(shell)?;
        }
        Ok(())
    }

    /// Publish one checked shell group and its proof at the same index.
    /// On either reservation failure leave every shell unclaimed so a
    /// retry can use the same IDs and retain the original cavity order.
    fn insert_solid(
        &mut self,
        solid: Solid,
        proofs: BuilderSolidCertificates,
    ) -> Result<SolidId, BuildError> {
        let id = SolidId::from_index(self.solids.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Solid))?;
        reserve_geometry_slot(&mut self.solids)?;
        reserve_geometry_slot(&mut self.solid_certificates)?;
        for shell in std::iter::once(&solid.outer).chain(&solid.voids) {
            self.shell_solid[shell.index()] = Some(id);
        }
        self.solids.push(solid);
        self.solid_certificates.push(proofs);
        Ok(id)
    }

    /// Adds a solid whose topology was already certified by an authoritative
    /// curve-region construction, without asking shape recognizers to rebuild
    /// that boundary as an independent path during commit.
    pub(crate) fn solid_with_curve_region_prism_certificate(
        &mut self,
        outer: ShellId,
        region: CurveRegion2,
        area: Option<Real>,
        z_min: Real,
        z_max: Real,
    ) -> Result<SolidId, BuildError> {
        self.solid_with_retained_certificate(
            outer,
            Vec::new(),
            CertifiedSolid {
                cylinder: None,
                sphere: None,
                sphere_pair: None,
                cone_frustum: None,
                torus: None,
                revolution: None,
                loft: None,
                curve_sweep: None,
                axial: None,
                tensor_graph: None,
                prism: Some(CertifiedPrismShell {
                    profile: CertifiedPrismProfile::CurveRegion { region, area },
                    origin: Point3::new(Real::zero(), Real::zero(), z_min.clone()),
                    u: Vector3::x(),
                    v: Vector3::y(),
                    extrusion: Vector3::from_xyz(Real::zero(), Real::zero(), z_max - z_min),
                    parameter_min: Real::zero(),
                    parameter_max: Real::one(),
                }),
            },
        )
    }

    /// Consume the staging area. Report all orphan uses, wires and faces
    /// together when diagnostic storage permits. Free geometry and sheet
    /// shells may remain. Move transferred records and eligible admission
    /// proofs into per-family tables, deriving missing families in order.
    /// A failed derivation or refused table prevents publication. On success
    /// each edge use carries image evidence and query caches start empty.
    /// The report itself and shared model header still require allocation.
    pub fn finish(mut self) -> Result<ArenaModel, ValidationReport> {
        crate::context::strict(|| {
            let mut errors = Vec::new();
            for (index, owner) in self.edge_use_wire.iter().enumerate() {
                if owner.is_none() {
                    push_geometry(
                        &mut errors,
                        BuildError::OrphanEdgeUse(EdgeUseId(index as u32)),
                    )
                    .map_err(storage_report)?;
                }
            }
            for (index, owner) in self.wire_face.iter().enumerate() {
                if owner.is_none() {
                    push_geometry(&mut errors, BuildError::OrphanWire(WireId(index as u32)))
                        .map_err(storage_report)?;
                }
            }
            for (index, owner) in self.face_shell.iter().enumerate() {
                if owner.is_none() {
                    push_geometry(&mut errors, BuildError::OrphanFace(FaceId(index as u32)))
                        .map_err(storage_report)?;
                }
            }
            if !errors.is_empty() {
                return Err(ValidationReport { errors });
            }
            for edge_use in &mut self.edge_uses {
                edge_use.image_certificate = true;
            }
            let face_count = self.faces.len();
            let mut proofs = std::mem::take(&mut self.solid_certificates);
            let certified_prisms =
                collect_geometry(self.solids.iter().enumerate().map(|(index, solid)| {
                    if let Some(certificate) = proofs[index]
                        .take_family(|certificate| &mut certificate.prism, solid.voids.is_empty())
                    {
                        Ok(certificate)
                    } else if solid.voids.is_empty() {
                        self.certified_prism_shell(solid.outer)
                    } else {
                        Ok(None)
                    }
                }))
                .map_err(single_validation_error)?;
            let certified_cylinders =
                collect_geometry(self.solids.iter().enumerate().map(|(index, solid)| {
                    if let Some(certificate) =
                        proofs[index].take_family(|certificate| &mut certificate.cylinder, true)
                    {
                        Ok(certificate)
                    } else {
                        self.certified_cylinder_solid(solid)
                    }
                }))
                .map_err(single_validation_error)?;
            let certified_lofts =
                collect_geometry(self.solids.iter().enumerate().map(|(index, solid)| {
                    if let Some(certificate) = proofs[index].take_family(
                        |certificate| &mut certificate.loft,
                        solid.voids.is_empty() && certified_prisms[index].is_none(),
                    ) {
                        Ok(certificate)
                    } else if solid.voids.is_empty() && certified_prisms[index].is_none() {
                        self.certified_loft_shell(solid.outer)
                    } else {
                        Ok(None)
                    }
                }))
                .map_err(single_validation_error)?;
            let certified_curve_sweeps =
                collect_geometry(self.solids.iter().enumerate().map(|(index, solid)| {
                    if let Some(certificate) = proofs[index].take_family(
                        |certificate| &mut certificate.curve_sweep,
                        solid.voids.is_empty(),
                    ) {
                        Ok(certificate)
                    } else if solid.voids.is_empty() {
                        self.certified_curve_sweep_shell(solid.outer)
                    } else {
                        Ok(None)
                    }
                }))
                .map_err(single_validation_error)?;
            let certified_spheres =
                collect_geometry(self.solids.iter().enumerate().map(|(index, solid)| {
                    if let Some(certificate) =
                        proofs[index].take_family(|certificate| &mut certificate.sphere, true)
                    {
                        Ok(certificate)
                    } else {
                        self.certified_sphere_solid(solid)
                    }
                }))
                .map_err(single_validation_error)?;
            let certified_sphere_pairs =
                collect_geometry(self.solids.iter().enumerate().map(|(index, solid)| {
                    if let Some(certificate) = proofs[index].take_family(
                        |certificate| &mut certificate.sphere_pair,
                        solid.voids.is_empty(),
                    ) {
                        Ok(certificate)
                    } else if solid.voids.is_empty() {
                        self.certified_sphere_pair_shell(solid.outer)
                    } else {
                        Ok(None)
                    }
                }))
                .map_err(single_validation_error)?;
            let certified_cone_frustums =
                collect_geometry(self.solids.iter().enumerate().map(|(index, solid)| {
                    if let Some(certificate) = proofs[index].take_family(
                        |certificate| &mut certificate.cone_frustum,
                        solid.voids.is_empty(),
                    ) {
                        Ok(certificate)
                    } else if solid.voids.is_empty() {
                        self.certified_cone_frustum_shell(solid.outer)
                    } else {
                        Ok(None)
                    }
                }))
                .map_err(single_validation_error)?;
            let certified_tori =
                collect_geometry(self.solids.iter().enumerate().map(|(index, solid)| {
                    if let Some(certificate) = proofs[index]
                        .take_family(|certificate| &mut certificate.torus, solid.voids.is_empty())
                    {
                        Ok(certificate)
                    } else if solid.voids.is_empty() {
                        self.certified_torus_shell(solid.outer)
                    } else {
                        Ok(None)
                    }
                }))
                .map_err(single_validation_error)?;
            let certified_revolutions =
                collect_geometry(self.solids.iter().enumerate().map(|(index, solid)| {
                    if let Some(certificate) = proofs[index].take_family(
                        |certificate| &mut certificate.revolution,
                        solid.voids.is_empty(),
                    ) {
                        Ok(certificate)
                    } else {
                        self.certified_revolution_solid(solid)
                    }
                }))
                .map_err(single_validation_error)?;
            let certified_axial_shells =
                collect_geometry(self.solids.iter().enumerate().map(|(index, solid)| {
                    let eligible = solid.voids.is_empty()
                        && certified_prisms[index].is_none()
                        && certified_cylinders[index].is_none()
                        && certified_lofts[index].is_none()
                        && certified_curve_sweeps[index].is_none()
                        && certified_spheres[index].is_none()
                        && certified_sphere_pairs[index].is_none()
                        && certified_cone_frustums[index].is_none()
                        && certified_tori[index].is_none()
                        && certified_revolutions[index].is_none();
                    if let Some(certificate) =
                        proofs[index].take_family(|proof| &mut proof.axial, eligible)
                    {
                        Ok(certificate)
                    } else if eligible {
                        self.certified_axial_shell(solid.outer)
                    } else {
                        Ok(None)
                    }
                }))
                .map_err(single_validation_error)?;
            let certified_tensor_graphs =
                collect_geometry(self.solids.iter().enumerate().map(|(index, solid)| {
                    let eligible = solid.voids.is_empty()
                        && certified_prisms[index].is_none()
                        && certified_cylinders[index].is_none()
                        && certified_lofts[index].is_none()
                        && certified_curve_sweeps[index].is_none()
                        && certified_spheres[index].is_none()
                        && certified_sphere_pairs[index].is_none()
                        && certified_cone_frustums[index].is_none()
                        && certified_tori[index].is_none()
                        && certified_revolutions[index].is_none()
                        && certified_axial_shells[index].is_none();
                    if let Some(certificate) =
                        proofs[index].take_family(|proof| &mut proof.tensor_graph, eligible)
                    {
                        Ok(certificate)
                    } else if eligible {
                        self.certified_tensor_graph_shell(solid.outer, Orientation::Forward)
                    } else {
                        Ok(None)
                    }
                }))
                .map_err(single_validation_error)?;
            drop(proofs);
            Ok(ArenaModel {
                data: Arc::new(ModelData {
                    vertices: self.vertices,
                    curves: self.curves,
                    pcurves: self.pcurves,
                    surfaces: self.surfaces,
                    edges: self.edges,
                    edge_uses: self.edge_uses,
                    wires: self.wires,
                    faces: self.faces,
                    shells: self.shells,
                    solids: self.solids,
                    vertex_edges: self.vertex_edges,
                    edge_uses_by_edge: self.edge_uses_by_edge,
                    edge_use_wire: commit_owners(self.edge_use_wire)?,
                    wire_face: commit_owners(self.wire_face)?,
                    face_shell: commit_owners(self.face_shell)?,
                    shell_solid: self.shell_solid,
                    solid_certificates_valid: commit_table(std::iter::repeat_n(
                        true,
                        certified_cylinders.len(),
                    ))?,
                    certified_cylinders,
                    certified_spheres,
                    certified_sphere_pairs,
                    certified_cone_frustums,
                    certified_tori,
                    certified_revolutions,
                    certified_lofts,
                    certified_curve_sweeps,
                    certified_prisms,
                    certified_axial_shells,
                    certified_tensor_graphs,
                    bounds: OnceLock::new(),
                    face_contours: commit_table((0..face_count).map(|_| OnceLock::new()))?,
                }),
            })
        })
    }

    /// Borrow the staged endpoint or report the missing vertex slot.
    pub(in crate::topology) fn vertex_ref(&self, id: VertexId) -> Result<&Vertex, BuildError> {
        self.vertices
            .get(id.index())
            .ok_or(BuildError::InvalidReference {
                kind: EntityKind::Vertex,
                index: id.index(),
            })
    }

    /// Borrow the staged spatial carrier or report the missing curve slot.
    pub(in crate::topology) fn curve_ref(&self, id: Curve3Id) -> Result<&Curve3, BuildError> {
        self.curves
            .get(id.index())
            .ok_or(BuildError::InvalidReference {
                kind: EntityKind::Curve3,
                index: id.index(),
            })
    }

    /// Borrow the staged face-local curve or report the missing pcurve slot.
    pub(in crate::topology) fn pcurve_ref(&self, id: PcurveId) -> Result<&Pcurve, BuildError> {
        self.pcurves
            .get(id.index())
            .ok_or(BuildError::InvalidReference {
                kind: EntityKind::Pcurve,
                index: id.index(),
            })
    }

    /// Borrow the staged support or report the missing surface slot.
    pub(in crate::topology) fn surface_ref(&self, id: SurfaceId) -> Result<&Surface, BuildError> {
        self.surfaces
            .get(id.index())
            .ok_or(BuildError::InvalidReference {
                kind: EntityKind::Surface,
                index: id.index(),
            })
    }

    /// Borrow the staged trimmed carrier and endpoints or report the missing edge slot.
    pub(in crate::topology) fn edge_ref(&self, id: EdgeId) -> Result<&Edge, BuildError> {
        self.edges
            .get(id.index())
            .ok_or(BuildError::InvalidReference {
                kind: EntityKind::Edge,
                index: id.index(),
            })
    }

    /// Borrow the staged directed occurrence or report the missing edge-use slot.
    pub(in crate::topology) fn edge_use_ref(&self, id: EdgeUseId) -> Result<&EdgeUse, BuildError> {
        self.edge_uses
            .get(id.index())
            .ok_or(BuildError::InvalidReference {
                kind: EntityKind::EdgeUse,
                index: id.index(),
            })
    }

    /// Borrow the staged ordered cycle or report the missing wire slot.
    pub(in crate::topology) fn wire_ref(&self, id: WireId) -> Result<&Wire, BuildError> {
        self.wires
            .get(id.index())
            .ok_or(BuildError::InvalidReference {
                kind: EntityKind::Wire,
                index: id.index(),
            })
    }

    /// Borrow the staged oriented support and trims or report the missing face slot.
    pub(in crate::topology) fn face_ref(&self, id: FaceId) -> Result<&Face, BuildError> {
        self.faces
            .get(id.index())
            .ok_or(BuildError::InvalidReference {
                kind: EntityKind::Face,
                index: id.index(),
            })
    }

    /// Borrow the staged connected face collection or report the missing shell slot.
    pub(in crate::topology) fn shell_ref(&self, id: ShellId) -> Result<&Shell, BuildError> {
        self.shells
            .get(id.index())
            .ok_or(BuildError::InvalidReference {
                kind: EntityKind::Shell,
                index: id.index(),
            })
    }

    /// Resolve the use and edge, swapping the vertex IDs for reverse
    /// traversal. Loop edges return the same vertex twice.
    pub(in crate::topology) fn directed_vertices(
        &self,
        edge_use: EdgeUseId,
    ) -> Result<(VertexId, VertexId), BuildError> {
        let edge_use = self.edge_use_ref(edge_use)?;
        let edge = self.edge_ref(edge_use.edge)?;
        Ok(match edge_use.direction {
            Direction::Forward => (edge.start, edge.end),
            Direction::Reversed => (edge.end, edge.start),
        })
    }
}
