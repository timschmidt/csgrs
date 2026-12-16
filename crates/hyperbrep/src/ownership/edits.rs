//! Stage replacements against references borrowed from the original revision.

use super::*;

/// A transaction bound to its source model revision.
///
/// Each replacement checks every reference against the original revision before
/// changing its staged record. Replacements can temporarily disagree with their
/// neighbors. Commit revalidates the assembled topology and returns a new
/// revision on success. The source remains available if validation fails.
#[derive(Clone, Debug)]
pub struct Edit {
    /// Immutable revision used to resolve incoming references throughout the transaction.
    pub(super) source: Model,
    /// Copy-on-write arena where replacements and transforms accumulate.
    pub(super) inner: ArenaEdit,
}

impl Edit {
    /// Returns the immutable source revision.
    pub fn source(&self) -> &Model {
        &self.source
    }

    /// Apply a supported invertible affine map to the current staged model.
    ///
    /// Reflections and changes of axial scale use the current wire and
    /// face assignments. Finish moving boundaries before these maps so
    /// each edge use and wire has one owner. An affine conversion of a
    /// cylindrical solid can require fresh validation of the staged prism.
    /// On error the previous edits remain available for repair and retry.
    pub fn transform(&mut self, transform: &Matrix4) -> Result<&mut Self, EditError> {
        self.inner.transform(transform)?;
        Ok(self)
    }

    /// Replace the exact point at the source vertex’s slot. Incident edges are checked at commit.
    pub fn replace_vertex(
        &mut self,
        id: VertexRef<'_>,
        point: GeometricPoint3,
    ) -> Result<&mut Self, EditError> {
        self.source
            .require_revision(id.model, EntityKind::Vertex)
            .map_err(EditError::Reference)?;
        self.inner.replace_vertex(id.id, point)?;
        Ok(self)
    }

    /// Replace the spatial carrier shared by all edges using this curve slot.
    pub fn replace_curve(
        &mut self,
        id: Curve3Ref<'_>,
        curve: Curve3,
    ) -> Result<&mut Self, EditError> {
        self.source
            .require_revision(id.model, EntityKind::Curve3)
            .map_err(EditError::Reference)?;
        self.inner.replace_curve(id.id, curve)?;
        Ok(self)
    }

    /// Replace the face-local curve used by all references to this pcurve slot.
    pub fn replace_pcurve(
        &mut self,
        id: PcurveRef<'_>,
        pcurve: Pcurve,
    ) -> Result<&mut Self, EditError> {
        self.source
            .require_revision(id.model, EntityKind::Pcurve)
            .map_err(EditError::Reference)?;
        self.inner.replace_pcurve(id.id, pcurve)?;
        Ok(self)
    }

    /// Replace the support geometry of every face using this surface slot.
    pub fn replace_surface(
        &mut self,
        id: SurfaceRef<'_>,
        surface: Surface,
    ) -> Result<&mut Self, EditError> {
        self.source
            .require_revision(id.model, EntityKind::Surface)
            .map_err(EditError::Reference)?;
        self.inner.replace_surface(id.id, surface)?;
        Ok(self)
    }

    /// Replace both endpoints, spatial carrier and exact trim of a shared edge.
    pub fn replace_edge(
        &mut self,
        id: EdgeRef<'_>,
        start: VertexRef<'_>,
        end: VertexRef<'_>,
        curve: Curve3Ref<'_>,
        domain: ParameterRange,
    ) -> Result<&mut Self, EditError> {
        self.source
            .require_revision(id.model, EntityKind::Edge)
            .map_err(EditError::Reference)?;
        self.source
            .require_revision(start.model, EntityKind::Vertex)
            .map_err(EditError::Reference)?;
        self.source
            .require_revision(end.model, EntityKind::Vertex)
            .map_err(EditError::Reference)?;
        self.source
            .require_revision(curve.model, EntityKind::Curve3)
            .map_err(EditError::Reference)?;
        self.inner
            .replace_edge(id.id, start.id, end.id, curve.id, domain)?;
        Ok(self)
    }

    /// Replace the spatial edge, traversal, pcurve and parameter map of one directed use.
    pub fn replace_edge_use(
        &mut self,
        id: EdgeUseRef<'_>,
        edge: EdgeRef<'_>,
        direction: Direction,
        pcurve: PcurveRef<'_>,
        parameter_correspondence: ParameterCorrespondence,
    ) -> Result<&mut Self, EditError> {
        self.source
            .require_revision(id.model, EntityKind::EdgeUse)
            .map_err(EditError::Reference)?;
        self.source
            .require_revision(edge.model, EntityKind::Edge)
            .map_err(EditError::Reference)?;
        self.source
            .require_revision(pcurve.model, EntityKind::Pcurve)
            .map_err(EditError::Reference)?;
        self.inner.replace_edge_use(
            id.id,
            edge.id,
            direction,
            pcurve.id,
            parameter_correspondence,
        )?;
        Ok(self)
    }

    /// Replace a wire’s ordered traversal with these source edge uses.
    pub fn replace_wire(
        &mut self,
        id: WireRef<'_>,
        edge_uses: &[EdgeUseRef<'_>],
    ) -> Result<&mut Self, EditError> {
        self.source
            .require_revision(id.model, EntityKind::Wire)
            .map_err(EditError::Reference)?;
        for item in edge_uses {
            self.source
                .require_revision(item.model, EntityKind::EdgeUse)
                .map_err(EditError::Reference)?;
        }
        self.inner
            .replace_wire(id.id, edge_uses.iter().map(|item| item.id).collect())?;
        Ok(self)
    }

    /// Give the face an oriented support, one outer wire and the specified inner wires.
    pub fn replace_face(
        &mut self,
        id: FaceRef<'_>,
        surface: SurfaceRef<'_>,
        orientation: Orientation,
        outer: WireRef<'_>,
        inner: &[WireRef<'_>],
    ) -> Result<&mut Self, EditError> {
        self.source
            .require_revision(id.model, EntityKind::Face)
            .map_err(EditError::Reference)?;
        self.source
            .require_revision(surface.model, EntityKind::Surface)
            .map_err(EditError::Reference)?;
        self.source
            .require_revision(outer.model, EntityKind::Wire)
            .map_err(EditError::Reference)?;
        for item in inner {
            self.source
                .require_revision(item.model, EntityKind::Wire)
                .map_err(EditError::Reference)?;
        }
        self.inner.replace_face(
            id.id,
            surface.id,
            orientation,
            outer.id,
            inner.iter().map(|item| item.id).collect(),
        )?;
        Ok(self)
    }

    /// Remove trimming wires and stage the entire oriented support as the face.
    pub fn replace_whole_face(
        &mut self,
        id: FaceRef<'_>,
        surface: SurfaceRef<'_>,
        orientation: Orientation,
    ) -> Result<&mut Self, EditError> {
        self.source
            .require_revision(id.model, EntityKind::Face)
            .map_err(EditError::Reference)?;
        self.source
            .require_revision(surface.model, EntityKind::Surface)
            .map_err(EditError::Reference)?;
        self.inner
            .replace_whole_face(id.id, surface.id, orientation)?;
        Ok(self)
    }

    /// Replace the shell’s face list in the supplied order.
    pub fn replace_shell(
        &mut self,
        id: ShellRef<'_>,
        faces: &[FaceRef<'_>],
    ) -> Result<&mut Self, EditError> {
        self.source
            .require_revision(id.model, EntityKind::Shell)
            .map_err(EditError::Reference)?;
        for item in faces {
            self.source
                .require_revision(item.model, EntityKind::Face)
                .map_err(EditError::Reference)?;
        }
        self.inner
            .replace_shell(id.id, faces.iter().map(|item| item.id).collect())?;
        Ok(self)
    }

    /// Set the solid’s material boundary and its explicit cavity shells.
    pub fn replace_solid(
        &mut self,
        id: SolidRef<'_>,
        outer: ShellRef<'_>,
        voids: &[ShellRef<'_>],
    ) -> Result<&mut Self, EditError> {
        self.source
            .require_revision(id.model, EntityKind::Solid)
            .map_err(EditError::Reference)?;
        self.source
            .require_revision(outer.model, EntityKind::Shell)
            .map_err(EditError::Reference)?;
        for item in voids {
            self.source
                .require_revision(item.model, EntityKind::Shell)
                .map_err(EditError::Reference)?;
        }
        self.inner
            .replace_solid(id.id, outer.id, voids.iter().map(|item| item.id).collect())?;
        Ok(self)
    }

    /// Validates staged changes and publishes an independent revision.
    pub fn commit(self) -> Result<Model, EditError> {
        self.inner.commit().map(Model::from_arena)
    }
}
