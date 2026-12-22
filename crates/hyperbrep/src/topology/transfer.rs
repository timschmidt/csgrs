//! Copy complete arenas or reachable solid records into a builder while preserving shared incidence.

use super::*;
use crate::reservation::{collect_geometry, reserved_geometry_buffer};
use std::ops::Index;

/// Record families that an exact edge subdivision can change. All
/// other records and solid certificates come from the source revision.
/// The four slices include original slots and any appended records.
pub(super) struct EdgeRecords<'a> {
    /// Vertex positions including any newly selected split point.
    pub(super) vertices: &'a [Vertex],
    /// Face-local restrictions, retaining shared source slots.
    pub(super) pcurves: &'a [Pcurve],
    /// Canonical edges in stable slot order.
    pub(super) edges: &'a [Edge],
    /// Directed uses with their current parameter correspondences.
    pub(super) edge_uses: &'a [EdgeUse],
    /// At most one replacement per changed wire. Other cycles are borrowed.
    pub(super) replacements: &'a [(WireId, Wire)],
}

impl EdgeRecords<'_> {
    /// Reserve the complete subdivision tables and their reverse links
    /// for a full replay. Existing buffers can contain earlier components
    /// or capacity from a previous attempt. Leave those buffers in place.
    fn prepare_full_replay(&self, builder: &mut ArenaModelBuilder) -> Result<(), BuildError> {
        /// Only a fresh destination can use the source count as its final size.
        fn prepare<T>(table: &mut Vec<T>, count: usize) -> crate::GeometryResult<()> {
            if table.capacity() == 0 {
                *table = reserved_geometry_buffer(count)?;
            }
            Ok(())
        }

        prepare(&mut builder.vertices, self.vertices.len())?;
        prepare(&mut builder.vertex_edges, self.vertices.len())?;
        prepare(&mut builder.pcurves, self.pcurves.len())?;
        prepare(&mut builder.edges, self.edges.len())?;
        prepare(&mut builder.edge_uses_by_edge, self.edges.len())?;
        prepare(&mut builder.edge_uses, self.edge_uses.len())?;
        prepare(&mut builder.edge_use_wire, self.edge_uses.len())?;
        Ok(())
    }
}

impl ArenaModel {
    /// Borrow the original incidence for ordinary transfers.
    fn edge_records(&self) -> EdgeRecords<'_> {
        EdgeRecords {
            vertices: &self.data.vertices,
            pcurves: &self.data.pcurves,
            edges: &self.data.edges,
            edge_uses: &self.data.edge_uses,
            replacements: &[],
        }
    }

    /// Replay all records with exact subdivisions of existing directed
    /// uses. The caller must preserve oriented boundary images and all
    /// original slots so the source solid proofs still apply. Rebuild
    /// reverse incidence and caches in the new arena. Discard the builder
    /// on a failed transfer or validation.
    pub(super) fn replay_subdivision(
        &self,
        records: EdgeRecords<'_>,
    ) -> Result<Self, ValidationReport> {
        let mut builder = ArenaModelBuilder::new();
        self.append_records(&mut builder, None, records)
            .map_err(single_validation_error)?;
        builder.finish()
    }

    /// Copy every record, including free geometry and sheet shells. Return
    /// destination solid IDs in source arena order. A build error can leave
    /// earlier records staged in the destination builder.
    pub(crate) fn append_to_builder(
        &self,
        builder: &mut ArenaModelBuilder,
    ) -> Result<Vec<SolidId>, BuildError> {
        let mapped = self.append_records(builder, None, self.edge_records())?;
        collect_geometry((0..self.data.solids.len()).map(|i| Ok(mapped[i])))
    }

    /// Copy each reachable record once in arena order. Return IDs in request
    /// order, including duplicates. Preserve curve-image points and valid proofs.
    /// An empty request stages nothing. An invalid ID fails before staging.
    /// Discard the destination on a later build or reservation failure.
    pub(crate) fn append_solids_to_builder(
        &self,
        builder: &mut ArenaModelBuilder,
        solids: &[SolidId],
    ) -> Result<Vec<SolidId>, BuildError> {
        if solids.is_empty() {
            return Ok(Vec::new());
        }
        let mapped = self.append_records(builder, Some(solids), self.edge_records())?;
        collect_geometry(solids.iter().map(|id| Ok(mapped[id.index()])))
    }

    /// Relocate dependencies before their consumers. A subdivision always
    /// transfers the full arena with only the affected wire cycles replaced.
    /// Selection and relocation share one checked slot per source record.
    /// An impossible layout reports numeric range failure and a refused
    /// reservation reports exhaustion through BuildError::Geometry.
    fn append_records(
        &self,
        builder: &mut ArenaModelBuilder,
        solids: Option<&[SolidId]>,
        records: EdgeRecords<'_>,
    ) -> Result<Mapped<SolidId>, BuildError> {
        let mut map = Relocation::new(self, &records, solids)?;
        if solids.is_none() {
            records.prepare_full_replay(builder)?;
        }
        map.vertices.copy(records.vertices, |_, vertex| {
            builder.vertex(vertex.point.clone())
        })?;
        map.curves
            .copy(&self.data.curves, |_, curve| builder.curve(curve.clone()))?;
        map.pcurves
            .copy(records.pcurves, |_, pcurve| builder.pcurve(pcurve.clone()))?;
        map.surfaces.copy(&self.data.surfaces, |_, surface| {
            builder.surface(surface.clone())
        })?;
        map.edges.copy(records.edges, |_, edge| {
            builder.edge_with_endpoint_certificate(
                map.vertices[edge.start.index()],
                map.vertices[edge.end.index()],
                map.curves[edge.curve.index()],
                edge.domain.clone(),
                edge.endpoint_certificate,
            )
        })?;
        map.edge_uses.copy(records.edge_uses, |_, edge_use| {
            builder.edge_use_with_image_certificate(
                map.edges[edge_use.edge.index()],
                edge_use.direction,
                map.pcurves[edge_use.pcurve.index()],
                edge_use.parameter_correspondence.clone(),
                edge_use.image_certificate,
            )
        })?;
        map.wires.copy(&self.data.wires, |index, original| {
            let wire = records
                .replacements
                .iter()
                .find(|(id, _)| id.index() == index)
                .map_or(original, |(_, replacement)| replacement);
            builder.wire_with_simplicity_certificate(
                collect_geometry::<_, BuildError>(
                    wire.edge_uses
                        .iter()
                        .map(|edge_use| Ok(map.edge_uses[edge_use.index()])),
                )?,
                wire.simplicity_certificate,
            )
        })?;
        map.faces
            .copy(&self.data.faces, |_, face| match &face.boundary {
                FaceBoundary::WholeSurface => {
                    builder.whole_face(map.surfaces[face.surface.index()], face.orientation)
                }
                FaceBoundary::Trimmed { outer, inner } => builder.face(
                    map.surfaces[face.surface.index()],
                    face.orientation,
                    map.wires[outer.index()],
                    collect_geometry::<_, BuildError>(
                        inner.iter().map(|wire| Ok(map.wires[wire.index()])),
                    )?,
                ),
            })?;
        map.shells.copy(&self.data.shells, |_, shell| {
            builder.shell(collect_geometry::<_, BuildError>(
                shell.faces.iter().map(|face| Ok(map.faces[face.index()])),
            )?)
        })?;
        map.solids.copy(&self.data.solids, |index, solid| {
            let outer = map.shells[solid.outer.index()];
            let voids = collect_geometry::<_, BuildError>(
                solid
                    .voids
                    .iter()
                    .map(|shell| Ok(map.shells[shell.index()])),
            )?;
            if self.data.solid_certificates_valid[index] {
                builder.solid_with_retained_certificate(
                    outer,
                    voids,
                    CertifiedSolid {
                        cylinder: self.data.certified_cylinders[index].clone(),
                        sphere: self.data.certified_spheres[index].clone(),
                        sphere_pair: self.data.certified_sphere_pairs[index].clone(),
                        cone_frustum: self.data.certified_cone_frustums[index].clone(),
                        torus: self.data.certified_tori[index].clone(),
                        revolution: self.data.certified_revolutions[index].clone(),
                        loft: self.data.certified_lofts[index].clone(),
                        curve_sweep: self.data.certified_curve_sweeps[index].clone(),
                        prism: self.data.certified_prisms[index].clone(),
                        axial: self.data.certified_axial_shells[index].clone(),
                        tensor_graph: self.data.certified_tensor_graphs[index].clone(),
                    },
                )
            } else {
                builder.solid(outer, voids)
            }
        })?;
        Ok(map.solids)
    }
}

/// Each source slot starts omitted or pending. Store the builder ID
/// in that same slot once its dependencies have been copied.
#[derive(Clone, Copy)]
enum Slot<T> {
    /// Outside the requested closure.
    Omitted,
    /// Selected for the next pass over this record family.
    Pending,
    /// Staged successfully and available to dependents.
    Copied(
        /// Destination ID in the builder's own numbering.
        T,
    ),
}

/// Source-indexed selection and destination IDs for one record family.
struct Mapped<T>(
    /// Exactly one slot per source record, including subdivision additions.
    Vec<Slot<T>>,
);

impl<T: Copy> Mapped<T> {
    /// Select all records for a full replay or start with an empty selection.
    fn new(count: usize, all: bool) -> Result<Self, BuildError> {
        let mut slots = reserved_geometry_buffer(count)?;
        slots.resize(count, if all { Slot::Pending } else { Slot::Omitted });
        Ok(Self(slots))
    }

    /// Mark a dependency during traversal. Return true on its first visit.
    fn select(&mut self, index: usize) -> bool {
        let slot = &mut self.0[index];
        if matches!(slot, Slot::Omitted) {
            *slot = Slot::Pending;
            true
        } else {
            false
        }
    }

    /// Copy each selected record in source order. Supply its original
    /// index so the caller can look up replacements and associated proofs.
    fn copy<R>(
        &mut self,
        records: &[R],
        mut copy: impl FnMut(usize, &R) -> Result<T, BuildError>,
    ) -> Result<(), BuildError> {
        assert_eq!(records.len(), self.0.len());
        for (index, slot) in self.0.iter_mut().enumerate() {
            if matches!(slot, Slot::Pending) {
                *slot = Slot::Copied(copy(index, &records[index])?);
            }
        }
        Ok(())
    }
}

impl<T> Index<usize> for Mapped<T> {
    /// Destination ID for a selected source record.
    type Output = T;

    /// Resolve an already copied dependency. Missing or pending records
    /// would violate reachability or dependency order in the transfer.
    fn index(&self, index: usize) -> &T {
        match &self.0[index] {
            Slot::Copied(id) => id,
            _ => unreachable!("selected topology has all its dependencies"),
        }
    }
}

/// Reachability and destination IDs for a single transfer.
struct Relocation {
    /// Endpoints of reachable spatial edges.
    vertices: Mapped<VertexId>,
    /// Spatial carriers of reachable edges.
    curves: Mapped<Curve3Id>,
    /// Face-local carriers of reachable directed uses.
    pcurves: Mapped<PcurveId>,
    /// Supports of reachable whole or trimmed faces.
    surfaces: Mapped<SurfaceId>,
    /// Shared spatial edges used by the selected boundaries.
    edges: Mapped<EdgeId>,
    /// Directed uses belonging to selected face wires.
    edge_uses: Mapped<EdgeUseId>,
    /// Outer and inner boundary wires of reachable faces.
    wires: Mapped<WireId>,
    /// Faces of the selected shells.
    faces: Mapped<FaceId>,
    /// Exterior and cavity shells referenced by the requested solids.
    shells: Mapped<ShellId>,
    /// Original solid slots requested for transfer.
    solids: Mapped<SolidId>,
}
impl Relocation {
    /// Trace each requested solid through its outer shell and cavities down to
    /// spatial endpoints and chart geometry. An out-of-range solid slot
    /// fails before copying starts.
    fn new(
        model: &ArenaModel,
        records: &EdgeRecords<'_>,
        solids: Option<&[SolidId]>,
    ) -> Result<Self, BuildError> {
        let all = solids.is_none();
        let mut selected = Self {
            vertices: Mapped::new(records.vertices.len(), all)?,
            curves: Mapped::new(model.data.curves.len(), all)?,
            pcurves: Mapped::new(records.pcurves.len(), all)?,
            surfaces: Mapped::new(model.data.surfaces.len(), all)?,
            edges: Mapped::new(records.edges.len(), all)?,
            edge_uses: Mapped::new(records.edge_uses.len(), all)?,
            wires: Mapped::new(model.data.wires.len(), all)?,
            faces: Mapped::new(model.data.faces.len(), all)?,
            shells: Mapped::new(model.data.shells.len(), all)?,
            solids: Mapped::new(model.data.solids.len(), all)?,
        };
        let Some(solids) = solids else {
            return Ok(selected);
        };
        for &id in solids {
            let solid = model.solid(id).ok_or(BuildError::InvalidReference {
                kind: EntityKind::Solid,
                index: id.index(),
            })?;
            if !selected.solids.select(id.index()) {
                continue;
            }
            for shell in std::iter::once(solid.outer).chain(solid.voids.iter().copied()) {
                selected.shells.select(shell.index());
                for &face in &model.data.shells[shell.index()].faces {
                    selected.faces.select(face.index());
                    let face = &model.data.faces[face.index()];
                    selected.surfaces.select(face.surface.index());
                    for wire in face.outer().into_iter().chain(face.inner().iter().copied()) {
                        selected.wires.select(wire.index());
                        for &edge_use in &model.data.wires[wire.index()].edge_uses {
                            selected.edge_uses.select(edge_use.index());
                            let edge_use = &model.data.edge_uses[edge_use.index()];
                            selected.pcurves.select(edge_use.pcurve.index());
                            if !selected.edges.select(edge_use.edge.index()) {
                                continue;
                            }
                            let edge = &model.data.edges[edge_use.edge.index()];
                            selected.curves.select(edge.curve.index());
                            selected.vertices.select(edge.start.index());
                            selected.vertices.select(edge.end.index());
                        }
                    }
                }
            }
        }
        Ok(selected)
    }
}

/// Reject every relocation table in turn before staging geometry.
/// Check the last table on full replay as well as selected transfer.
#[cfg(test)]
#[test]
fn transfer_table_storage_retry() {
    use crate::reservation::with_refused_reservation;
    let (source, solid) =
        crate::construction::cuboid(Point3::origin(), Point3::new(1.into(), 2.into(), 3.into()))
            .unwrap();
    let mut target = ArenaModelBuilder::new();
    let mut run = || source.append_solids_to_builder(&mut target, &[solid]);
    for result in [
        with_refused_reservation::<Slot<VertexId>, _>(0, &mut run),
        with_refused_reservation::<Slot<Curve3Id>, _>(0, &mut run),
        with_refused_reservation::<Slot<PcurveId>, _>(0, &mut run),
        with_refused_reservation::<Slot<SurfaceId>, _>(0, &mut run),
        with_refused_reservation::<Slot<EdgeId>, _>(0, &mut run),
        with_refused_reservation::<Slot<EdgeUseId>, _>(0, &mut run),
        with_refused_reservation::<Slot<WireId>, _>(0, &mut run),
        with_refused_reservation::<Slot<FaceId>, _>(0, &mut run),
        with_refused_reservation::<Slot<ShellId>, _>(0, &mut run),
        with_refused_reservation::<Slot<SolidId>, _>(0, &mut run),
        with_refused_reservation::<Slot<SolidId>, _>(0, || source.append_to_builder(&mut target)),
    ] {
        assert_eq!(
            result,
            Err(BuildError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        );
    }
    assert!(target.vertices.is_empty());
    assert_eq!(source.append_to_builder(&mut target).unwrap(), [solid]);
    assert_eq!(
        target.finish().unwrap().to_json().unwrap(),
        source.to_json().unwrap()
    );
}

/// Each full replay knows the sizes of the subdivision tables. Deny
/// the second allocation of each element type. The first complete
/// revision must fit, the next must fail and a retry must replay it.
#[cfg(test)]
#[test]
fn transfer_incidence_reservations() {
    /// An allocation inside the first replay would consume the refusal
    /// too early. Verify the error layer as well as the retry bytes.
    fn check<T>(model: &ArenaModel) {
        let archive = model.to_json().unwrap();
        let first = crate::reservation::with_refused_reservation::<T, _>(1, || {
            let first = model.revalidated().unwrap();
            let report = first.revalidated().unwrap_err();
            assert_eq!(
                report.errors(),
                &[BuildError::Geometry(GeometryError::Numeric(
                    hyperreal::Problem::Exhausted
                ))]
            );
            first
        });
        assert_eq!(model.to_json().unwrap(), archive);
        assert_eq!(first.to_json().unwrap(), archive);
        assert_eq!(first.revalidated().unwrap().to_json().unwrap(), archive);
    }
    let (source, solid) =
        crate::construction::cuboid(Point3::origin(), Point3::new(2.into(), 3.into(), 4.into()))
            .unwrap();
    let edge = source.edges().next().unwrap().0;
    let (cut, _) = source
        .split_edge(edge, (Real::one() / Real::from(2)).unwrap().into())
        .unwrap();
    assert_eq!(cut.solid_volume(solid).unwrap(), Real::from(24));
    assert_eq!(cut.counts().edge_uses, 26);
    check::<Vertex>(&cut);
    check::<Vec<EdgeId>>(&cut);
    check::<Edge>(&cut);
    check::<Vec<EdgeUseId>>(&cut);
    check::<Pcurve>(&cut);
    check::<EdgeUse>(&cut);
    check::<Option<WireId>>(&cut);
}
