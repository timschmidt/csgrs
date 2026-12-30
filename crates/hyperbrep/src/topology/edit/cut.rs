//! Staging shared by open and closed face cuts. Only the edited record
//! families need copies. The validating builder reconstructs incidence,
//! proofs and cold query caches before the revision can escape.

use super::edge::copy_for_extension;
use crate::reservation::{collect_geometry, copy_slice, reserved_geometry_buffer};
use crate::topology::*;

/// Records needed to assemble two faces on one existing support. Original
/// slots survive the cut. New records follow the order supplied by the edit.
pub(super) struct FaceCut<'a> {
    /// Immutable revision after any boundary attachments.
    source: &'a ArenaModel,
    /// Existing points and any new interior junctions or seam points.
    vertices: Vec<Vertex>,
    /// One new spatial carrier per cutting edge.
    curves: Vec<Curve3>,
    /// Separate directed charts for both occurrences of each cutting edge.
    pcurves: Vec<Pcurve>,
    /// Canonical edges in the traversal of the supplied cut.
    edges: Vec<Edge>,
    /// Two new uses per cutting edge in the caller's slot order.
    uses: Vec<EdgeUse>,
}

impl<'a> FaceCut<'a> {
    /// Reserve the final table sizes before appending any records. The caller
    /// supplies the number of new vertices and edges. Reject overflow and
    /// propagate refused storage. Individual carrier clones may allocate.
    pub(super) fn new(
        source: &'a ArenaModel,
        vertices: usize,
        edges: usize,
    ) -> Result<Self, TopologyEditError> {
        let data = &source.data;
        let uses = edges
            .checked_mul(2)
            .ok_or(BuildError::CapacityExceeded(EntityKind::EdgeUse))?;
        Ok(Self {
            source,
            vertices: copy_for_extension(&data.vertices, vertices)?,
            curves: copy_for_extension(&data.curves, edges)?,
            pcurves: copy_for_extension(&data.pcurves, uses)?,
            edges: copy_for_extension(&data.edges, edges)?,
            uses: copy_for_extension(&data.edge_uses, uses)?,
        })
    }

    /// Append one new point in its original exact representation.
    pub(super) fn vertex(&mut self, point: GeometricPoint3) -> Result<VertexId, BuildError> {
        let id = VertexId::from_index(self.vertices.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Vertex))?;
        self.vertices.push(Vertex { point });
        Ok(id)
    }

    /// Store the complete supplied carrier and its own domain. Only a
    /// caller that proved both endpoint incidences can transfer that proof.
    pub(super) fn edge(
        &mut self,
        start: VertexId,
        end: VertexId,
        spatial: Curve3,
        endpoint_certificate: bool,
    ) -> Result<EdgeId, BuildError> {
        let curve = Curve3Id::from_index(self.curves.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Curve3))?;
        let domain = spatial.domain().clone();
        self.curves.push(spatial);
        let id = EdgeId::from_index(self.edges.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Edge))?;
        self.edges.push(Edge {
            start,
            end,
            curve,
            domain,
            endpoint_certificate,
        });
        Ok(id)
    }

    /// Pair the directed chart with its parameter law. The caller must
    /// either supply a whole-image proof on this support or request validation.
    pub(super) fn edge_use(
        &mut self,
        edge: EdgeId,
        direction: Direction,
        (chart, parameter_correspondence): (Pcurve, ParameterCorrespondence),
        image_certificate: bool,
    ) -> Result<EdgeUseId, BuildError> {
        let pcurve = PcurveId::from_index(self.pcurves.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Pcurve))?;
        self.pcurves.push(chart);
        let id = EdgeUseId::from_index(self.uses.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::EdgeUse))?;
        self.uses.push(EdgeUse {
            edge,
            direction,
            pcurve,
            parameter_correspondence,
            image_certificate,
        });
        Ok(id)
    }

    /// Copy unchanged cycles, optionally replacing one outer path. Its old
    /// simplicity proof cannot justify the new path. Reserve every nested
    /// list before copying and leave space for the requested new wires.
    pub(super) fn wires(
        &self,
        additional: usize,
        mut replacement: Option<(WireId, Vec<EdgeUseId>)>,
    ) -> Result<Vec<Wire>, TopologyEditError> {
        let original = &self.source.data.wires;
        let mut wires = reserved_geometry_buffer(
            original
                .len()
                .checked_add(additional)
                .ok_or(BuildError::CapacityExceeded(EntityKind::Wire))?,
        )?;
        for (index, wire) in original.iter().enumerate() {
            if replacement
                .as_ref()
                .is_some_and(|(id, _)| id.index() == index)
            {
                let (_, edge_uses) = replacement.take().expect("matched wire");
                wires.push(Wire {
                    edge_uses,
                    simplicity_certificate: false,
                });
            } else {
                wires.push(Wire {
                    edge_uses: copy_slice(&wire.edge_uses)?,
                    simplicity_certificate: wire.simplicity_certificate,
                });
            }
        }
        Ok(wires)
    }

    /// Borrow the new geometry for path queries or replay. Until the
    /// replacement faces and shells are supplied, only edge and use IDs
    /// may be followed from the new paths.
    fn records(&self) -> transfer::Subdivision<'_> {
        transfer::Subdivision {
            vertices: &self.vertices,
            curves: &self.curves,
            pcurves: &self.pcurves,
            edges: &self.edges,
            edge_uses: &self.uses,
            ..self.source.subdivision()
        }
    }

    /// Reassemble one candidate path for hole classification. Only the
    /// original outer slot has a known plane for image projection. The new
    /// wire still uses the supplied charts until the builder binds it.
    pub(super) fn path(
        &self,
        wire: &Wire,
        surface: Option<&Surface>,
    ) -> Result<CurvePath2, GeometryError> {
        let images = self.records().wire_images(wire, surface)?;
        Ok(CurvePath2::try_new(wire_geometry::coalesce_restrictions(
            images,
        )?)?)
    }

    /// Replace the source face boundary and insert its sibling immediately
    /// after it in the owning shell. Propagate staging errors separately
    /// from the builder report. Mark the listed changed wires as proved
    /// only after full replay, including their new nesting relationships.
    pub(super) fn finish(
        self,
        face_id: FaceId,
        mut wires: Vec<Wire>,
        retained: FaceBoundary,
        appended: FaceBoundary,
        changed: &[WireId],
    ) -> Result<(ArenaModel, FaceId), TopologyEditError> {
        let data = &self.source.data;
        let face = &data.faces[face_id.index()];
        for id in changed {
            wires[id.index()].simplicity_certificate = false;
        }
        let mut retained = Some(retained);
        let mut faces = reserved_geometry_buffer(
            data.faces
                .len()
                .checked_add(1)
                .ok_or(BuildError::CapacityExceeded(EntityKind::Face))?,
        )?;
        for (index, source) in data.faces.iter().enumerate() {
            let boundary = if index == face_id.index() {
                retained.take().expect("one original face at the cut ID")
            } else if let Some(outer) = source.outer() {
                FaceBoundary::Trimmed {
                    outer,
                    inner: copy_slice(source.inner())?,
                }
            } else {
                FaceBoundary::WholeSurface
            };
            faces.push(Face {
                surface: source.surface,
                orientation: source.orientation,
                boundary,
            });
        }
        let second_face = FaceId::from_index(faces.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Face))?;
        faces.push(Face {
            surface: face.surface,
            orientation: face.orientation,
            boundary: appended,
        });
        let owner = data.face_shell[face_id.index()];
        let shells = collect_geometry::<_, GeometryError>(data.shells.iter().enumerate().map(
            |(index, shell)| {
                let insert = index == owner.index();
                let mut faces = copy_for_extension(&shell.faces, usize::from(insert))?;
                if insert {
                    let position = faces
                        .iter()
                        .position(|id| *id == face_id)
                        .expect("validated face-shell adjacency");
                    faces.insert(position + 1, second_face);
                }
                Ok(Shell { faces })
            },
        ))?;
        let mut validated = self
            .source
            .replay_subdivision(transfer::Subdivision {
                wires: &wires,
                faces: &faces,
                shells: &shells,
                ..self.records()
            })
            .map_err(TopologyEditError::Validation)?;
        let records = Arc::get_mut(&mut validated.data).expect("new subdivision owns its arena");
        for id in changed {
            records.wires[id.index()].simplicity_certificate = true;
        }
        Ok((validated, second_face))
    }
}
