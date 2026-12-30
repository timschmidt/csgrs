//! Stage replacements against references borrowed from the original revision.

use super::*;
use crate::reservation::geometry_table;

/// A transaction bound to its source model revision.
///
/// Each replacement checks every reference against the original revision before
/// changing its staged record. For lists, even the last reference is checked
/// before reserving the ID buffer. A foreign reference returns
/// [`EditError::Reference`]. Refusal of that buffer returns
/// [`EditError::Geometry`] with numeric exhaustion. Either failure leaves
/// earlier edits in place and the rejected replacement can be retried.
/// Copying the backing arena on the first write can allocate separately.
///
/// Replacements can temporarily disagree with their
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

    /// Replace a wire’s traversal in slice order. Check the revision of
    /// every use before allocating the list. Preserve repetitions so a
    /// conflicting owner can be diagnosed at chart refresh or commit.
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
            .replace_wire(id.id, geometry_table(edge_uses.iter().map(|item| item.id))?)?;
        Ok(self)
    }

    /// Stage a trimmed face with the given orientation. Check the support,
    /// outer boundary and all inner wires against the source revision
    /// before copying inner IDs in order. Commit checks nesting.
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
            geometry_table(inner.iter().map(|item| item.id))?,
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

    /// Replace shell membership in slice order. All faces must come from
    /// the source revision. A refused list leaves the previous membership
    /// intact. Commit checks connectivity and ownership.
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
            .replace_shell(id.id, geometry_table(faces.iter().map(|item| item.id))?)?;
        Ok(self)
    }

    /// Stage the outer shell and the ordered list of cavity shells.
    /// Check all revisions before copying the list. Commit validates the
    /// resulting solid, including separation of the cavities.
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
        self.inner.replace_solid(
            id.id,
            outer.id,
            geometry_table(voids.iter().map(|item| item.id))?,
        )?;
        Ok(self)
    }

    /// Consume the transaction and validate the assembled records.
    /// A successful commit issues a fresh revision even if the edits
    /// restored the original geometry. A validation failure leaves the
    /// source model available for a new transaction.
    pub fn commit(self) -> Result<Model, EditError> {
        self.inner.commit().map(Model::from_arena)
    }
}

#[cfg(test)]
mod tests {
    //! A denied list must not enter the transaction or discard earlier changes.
    use super::*;

    /// Compare two through holes with cavities of the same footprint.
    /// Each footprint has area four. Only the cavities have material
    /// above and below their six-unit height.
    fn perforated(closed: bool) -> Model {
        let square = |a: i32, b: i32| {
            [(a, a), (b, a), (b, b), (a, b)]
                .map(|(x, y)| Point2::new(x.into(), y.into()))
                .to_vec()
        };
        let holes = [square(1, 3), square(6, 8)];
        let rim = square(0, 10);
        if closed {
            let voids = holes.map(|profile| builder::ExtrusionVoid {
                profile,
                z_min: 2.into(),
                z_max: 8.into(),
            });
            builder::extrude_with_voids(&rim, 0.into(), 10.into(), &voids)
        } else {
            builder::extrude_region(&rim, &holes, 0.into(), 10.into())
        }
        .unwrap()
        .into_model()
    }

    /// The last foreign reference wins over a pending reservation failure.
    /// A valid list must then reach the same reservation before staging.
    fn refuse_list<T>(
        kind: EntityKind,
        count: usize,
        mut replace: impl FnMut(bool) -> Result<(), EditError>,
    ) {
        let failure = crate::reservation::with_refused_layout::<T, _>(Some(count), 0, || {
            assert_eq!(
                replace(true),
                Err(EditError::Reference(GeometryReferenceError::ForeignModel {
                    kind
                }))
            );
            replace(false)
        });
        assert_eq!(
            failure,
            Err(EditError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        );
    }

    /// Change the starting use of a cap wire, then reverse the order
    /// of its two holes and rotate the shell's face list. A reflection
    /// reverses each wire after the new order has been installed.
    #[test]
    fn edit_trim_lists_retry() {
        let model = perforated(false);
        let foreign = perforated(false);
        let source = model.to_json().unwrap();
        let cap = model.faces().find(|face| face.inner().len() == 2).unwrap();
        let wire = cap.outer().unwrap();
        let shell = cap.shell();
        let mut uses: Vec<_> = wire.edge_uses().collect();
        let mut holes: Vec<_> = cap.inner().collect();
        let mut faces: Vec<_> = shell.faces().collect();
        uses.rotate_left(1);
        holes.reverse();
        faces.rotate_left(1);
        let translation = Matrix4::affine_translation([3.into(), 0.into(), 0.into()]);
        let mut edit = model.edit();
        edit.transform(&translation).unwrap();
        let before = edit.clone().commit().unwrap().to_json().unwrap();
        let mut bad = uses.clone();
        *bad.last_mut().unwrap() = foreign.edge_uses().next().unwrap();
        refuse_list::<EdgeUseId>(EntityKind::EdgeUse, uses.len(), |wrong| {
            edit.replace_wire(wire, if wrong { &bad } else { &uses })
                .map(|_| ())
        });
        assert_eq!(edit.clone().commit().unwrap().to_json().unwrap(), before);
        edit.replace_wire(wire, &uses).unwrap();

        let before = edit.clone().commit().unwrap().to_json().unwrap();
        let mut bad = holes.clone();
        *bad.last_mut().unwrap() = foreign.wires().next().unwrap();
        refuse_list::<WireId>(EntityKind::Wire, holes.len(), |wrong| {
            edit.replace_face(
                cap,
                cap.surface(),
                cap.orientation(),
                wire,
                if wrong { &bad } else { &holes },
            )
            .map(|_| ())
        });
        assert_eq!(edit.clone().commit().unwrap().to_json().unwrap(), before);
        edit.replace_face(cap, cap.surface(), cap.orientation(), wire, &holes)
            .unwrap();

        let before = edit.clone().commit().unwrap().to_json().unwrap();
        let mut bad = faces.clone();
        *bad.last_mut().unwrap() = foreign.faces().next().unwrap();
        refuse_list::<FaceId>(EntityKind::Face, faces.len(), |wrong| {
            edit.replace_shell(shell, if wrong { &bad } else { &faces })
                .map(|_| ())
        });
        assert_eq!(edit.clone().commit().unwrap().to_json().unwrap(), before);
        edit.replace_shell(shell, &faces).unwrap();
        edit.transform(&Matrix4::affine_nonuniform_scale([
            (-1).into(),
            1.into(),
            1.into(),
        ]))
        .unwrap();
        let moved = edit.commit().unwrap();
        let json = moved.to_json().unwrap();
        let replay = RawModel::from_json(&json, &ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(replay.to_json().unwrap(), json);
        for result in [&moved, &replay] {
            let face = result.faces().nth(cap.index()).unwrap();
            assert!(
                face.inner()
                    .map(WireRef::index)
                    .eq(holes.iter().map(|w| w.index()))
            );
            assert!(
                face.outer()
                    .unwrap()
                    .edge_uses()
                    .map(EdgeUseRef::index)
                    .eq(uses.iter().rev().map(|u| u.index()))
            );
            assert!(
                face.shell()
                    .faces()
                    .map(FaceRef::index)
                    .eq(faces.iter().map(|f| f.index()))
            );
            let solid = face.shell().solid().unwrap();
            assert_eq!(solid.volume().unwrap(), Real::from(920));
            for (x, expected) in [
                (-5, SolidPointLocation::Outside),
                (-8, SolidPointLocation::Inside),
            ] {
                let p = Point3::new(x.into(), 2.into(), 4.into());
                assert_eq!(solid.classify_point(&p).unwrap(), expected);
            }
        }
        assert_eq!(model.to_json().unwrap(), source);
    }

    /// Swap cavity shells after a translation. Compare the pre-retry
    /// order and check material below and inside the first cavity.
    #[test]
    fn edit_cavity_list_retry() {
        let model = perforated(true);
        let foreign = perforated(true);
        let solid = model.solids().next().unwrap();
        let mut voids: Vec<_> = solid.voids().collect();
        voids.reverse();
        let bad = [voids[0], foreign.shells().next().unwrap()];
        let mut edit = model.edit();
        edit.transform(&Matrix4::affine_translation([3.into(), 0.into(), 0.into()]))
            .unwrap();
        refuse_list::<ShellId>(EntityKind::Shell, voids.len(), |wrong| {
            edit.replace_solid(solid, solid.outer(), if wrong { &bad } else { &voids })
                .map(|_| ())
        });
        let before = edit.clone().commit().unwrap();
        let first = before.solids().next().unwrap();
        assert!(
            first
                .voids()
                .map(ShellRef::index)
                .eq(solid.voids().map(ShellRef::index))
        );
        edit.replace_solid(solid, solid.outer(), &voids).unwrap();
        let moved = edit.commit().unwrap();
        let changed = moved.solids().next().unwrap();
        assert!(
            changed
                .voids()
                .map(ShellRef::index)
                .eq(voids.iter().map(|s| s.index()))
        );
        for body in [first, changed] {
            assert_eq!(body.volume().unwrap(), Real::from(952));
            for (z, expected) in [
                (1, SolidPointLocation::Inside),
                (4, SolidPointLocation::Outside),
            ] {
                let p = Point3::new(5.into(), 2.into(), z.into());
                assert_eq!(body.classify_point(&p).unwrap(), expected);
            }
        }
    }
}
