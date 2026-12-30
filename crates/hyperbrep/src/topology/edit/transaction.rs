//! Stage replacements by arena index. The target slot must exist. New
//! references, geometry and incidence are checked together on validation,
//! so callers can repair dependent records in the same transaction.
//! Replacements invalidate cached geometry and reusable certificates.
//! Wire and face changes can also require fresh chart ownership before
//! transforming. The original immutable model survives a rejected commit.

use crate::topology::*;

impl ArenaEdit {
    /// Rebuild only the reverse links consumed by chart transport. A wire
    /// or use may move several times between transforms. Writing the last
    /// assigned owner during replacement would get a reverted swap wrong.
    /// Other geometry and incidence checks still belong to commit.
    fn refresh_chart_owners(&mut self) -> Result<(), EditError> {
        let invalid = |error| EditError::Validation(single_validation_error(error));
        let data = Arc::make_mut(&mut self.staged.data);
        let mut seen = crate::reservation::reserved_geometry_buffer(
            data.edge_uses.len().max(data.wires.len()),
        )?;
        seen.resize(data.edge_uses.len(), false);
        for (index, wire) in data.wires.iter().enumerate() {
            for &item in &wire.edge_uses {
                if std::mem::replace(&mut seen[item.index()], true) {
                    return Err(invalid(BuildError::EdgeUseAlreadyOwned(item)));
                }
                data.edge_use_wire[item.index()] = WireId(index as u32);
            }
        }
        if let Some(index) = seen.iter().position(|owned| !owned) {
            return Err(invalid(BuildError::OrphanEdgeUse(EdgeUseId(index as u32))));
        }
        seen.clear();
        seen.resize(data.wires.len(), false);
        for (index, face) in data.faces.iter().enumerate() {
            for &item in face.boundary_wires() {
                if std::mem::replace(&mut seen[item.index()], true) {
                    return Err(invalid(BuildError::WireAlreadyOwned(item)));
                }
                data.wire_face[item.index()] = FaceId(index as u32);
            }
        }
        if let Some(index) = seen.iter().position(|owned| !owned) {
            return Err(invalid(BuildError::OrphanWire(WireId(index as u32))));
        }
        self.chart_owners_dirty = false;
        Ok(())
    }

    /// Apply a supported invertible affine transform to the staged model.
    /// Resolve chart ownership only for reflections and changed axial scales.
    /// A cylindrical prism can require fresh admission after any replacement.
    /// On failure only derived lookup tables may have been refreshed.
    pub fn transform(&mut self, transform: &Matrix4) -> Result<&mut Self, EditError> {
        crate::context::strict(|| {
            let reflected = affine_transform_orientation(transform)? == std::cmp::Ordering::Less;
            let metric = crate::geometry::TransformMetric::new(transform);
            if self.staged.needs_prism_conversion(&metric)
                && self.staged.data.solid_certificates_valid.contains(&false)
            {
                let admitted = self.staged.revalidated().map_err(EditError::Validation)?;
                self.staged = admitted.transformed_with_metric(metric, reflected)?;
                self.chart_owners_dirty = false;
            } else {
                if self.chart_owners_dirty
                    && (reflected
                        || matches!(self.staged.axial_scale(&metric), Ok(Some(scale)) if scale != &Real::one()))
                {
                    self.refresh_chart_owners()?;
                }
                self.staged = self.staged.transformed_with_metric(metric, reflected)?;
            }
            Ok(self)
        })
    }

    /// Replaces one exact vertex point while retaining its stable ID.
    pub fn replace_vertex(
        &mut self,
        id: VertexId,
        point: GeometricPoint3,
    ) -> Result<&mut Self, EditError> {
        crate::context::strict(|| {
            let data = Arc::make_mut(&mut self.staged.data);
            let Some(vertex) = data.vertices.get_mut(id.index()) else {
                return Err(EditError::InvalidReference {
                    kind: EntityKind::Vertex,
                    index: id.index(),
                });
            };
            vertex.point = point;
            invalidate_model_certificates(data);
            reset_model_caches(data)?;
            Ok(self)
        })
    }

    /// Replaces one spatial curve while retaining its stable ID.
    pub fn replace_curve(&mut self, id: Curve3Id, curve: Curve3) -> Result<&mut Self, EditError> {
        crate::context::strict(|| {
            let data = Arc::make_mut(&mut self.staged.data);
            let Some(slot) = data.curves.get_mut(id.index()) else {
                return Err(EditError::InvalidReference {
                    kind: EntityKind::Curve3,
                    index: id.index(),
                });
            };
            *slot = curve;
            invalidate_model_certificates(data);
            reset_model_caches(data)?;
            Ok(self)
        })
    }

    /// Replaces one face-local pcurve while retaining its stable ID.
    pub fn replace_pcurve(&mut self, id: PcurveId, pcurve: Pcurve) -> Result<&mut Self, EditError> {
        crate::context::strict(|| {
            let data = Arc::make_mut(&mut self.staged.data);
            let Some(slot) = data.pcurves.get_mut(id.index()) else {
                return Err(EditError::InvalidReference {
                    kind: EntityKind::Pcurve,
                    index: id.index(),
                });
            };
            *slot = pcurve;
            invalidate_model_certificates(data);
            reset_model_caches(data)?;
            Ok(self)
        })
    }

    /// Replaces one support surface while retaining its stable ID.
    pub fn replace_surface(
        &mut self,
        id: SurfaceId,
        surface: Surface,
    ) -> Result<&mut Self, EditError> {
        crate::context::strict(|| {
            let data = Arc::make_mut(&mut self.staged.data);
            let Some(slot) = data.surfaces.get_mut(id.index()) else {
                return Err(EditError::InvalidReference {
                    kind: EntityKind::Surface,
                    index: id.index(),
                });
            };
            *slot = surface;
            invalidate_model_certificates(data);
            reset_model_caches(data)?;
            Ok(self)
        })
    }

    /// Replaces one edge's topology, carrier, and retained domain.
    pub fn replace_edge(
        &mut self,
        id: EdgeId,
        start: VertexId,
        end: VertexId,
        curve: Curve3Id,
        domain: ParameterRange,
    ) -> Result<&mut Self, EditError> {
        crate::context::strict(|| {
            let data = Arc::make_mut(&mut self.staged.data);
            let Some(slot) = data.edges.get_mut(id.index()) else {
                return Err(EditError::InvalidReference {
                    kind: EntityKind::Edge,
                    index: id.index(),
                });
            };
            *slot = Edge {
                start,
                end,
                curve,
                domain,
                endpoint_certificate: false,
            };
            invalidate_model_certificates(data);
            reset_model_caches(data)?;
            Ok(self)
        })
    }

    /// Replaces one oriented edge use and its exact parameter correspondence.
    pub fn replace_edge_use(
        &mut self,
        id: EdgeUseId,
        edge: EdgeId,
        direction: Direction,
        pcurve: PcurveId,
        parameter_correspondence: ParameterCorrespondence,
    ) -> Result<&mut Self, EditError> {
        crate::context::strict(|| {
            let data = Arc::make_mut(&mut self.staged.data);
            let Some(slot) = data.edge_uses.get_mut(id.index()) else {
                return Err(EditError::InvalidReference {
                    kind: EntityKind::EdgeUse,
                    index: id.index(),
                });
            };
            *slot = EdgeUse {
                edge,
                direction,
                pcurve,
                parameter_correspondence,
                image_certificate: false,
            };
            invalidate_model_certificates(data);
            reset_model_caches(data)?;
            Ok(self)
        })
    }

    /// Replaces one wire's ordered edge-use sequence.
    pub fn replace_wire(
        &mut self,
        id: WireId,
        edge_uses: Vec<EdgeUseId>,
    ) -> Result<&mut Self, EditError> {
        crate::context::strict(|| {
            let data = Arc::make_mut(&mut self.staged.data);
            let Some(slot) = data.wires.get_mut(id.index()) else {
                return Err(EditError::InvalidReference {
                    kind: EntityKind::Wire,
                    index: id.index(),
                });
            };
            self.chart_owners_dirty |= slot.edge_uses != edge_uses;
            *slot = Wire {
                edge_uses,
                simplicity_certificate: false,
            };
            invalidate_model_certificates(data);
            reset_model_caches(data)?;
            Ok(self)
        })
    }

    /// Replaces one face's surface, orientation, and boundary wires.
    pub fn replace_face(
        &mut self,
        id: FaceId,
        surface: SurfaceId,
        orientation: Orientation,
        outer: WireId,
        inner: Vec<WireId>,
    ) -> Result<&mut Self, EditError> {
        crate::context::strict(|| {
            let data = Arc::make_mut(&mut self.staged.data);
            let Some(slot) = data.faces.get_mut(id.index()) else {
                return Err(EditError::InvalidReference {
                    kind: EntityKind::Face,
                    index: id.index(),
                });
            };
            self.chart_owners_dirty |= slot.outer() != Some(outer) || slot.inner() != inner;
            *slot = Face {
                surface,
                orientation,
                boundary: FaceBoundary::Trimmed { outer, inner },
            };
            invalidate_model_certificates(data);
            reset_model_caches(data)?;
            Ok(self)
        })
    }

    /// Replaces one face with the complete closed support surface.
    pub fn replace_whole_face(
        &mut self,
        id: FaceId,
        surface: SurfaceId,
        orientation: Orientation,
    ) -> Result<&mut Self, EditError> {
        crate::context::strict(|| {
            let data = Arc::make_mut(&mut self.staged.data);
            let Some(slot) = data.faces.get_mut(id.index()) else {
                return Err(EditError::InvalidReference {
                    kind: EntityKind::Face,
                    index: id.index(),
                });
            };
            self.chart_owners_dirty |= slot.outer().is_some();
            *slot = Face {
                surface,
                orientation,
                boundary: FaceBoundary::WholeSurface,
            };
            invalidate_model_certificates(data);
            reset_model_caches(data)?;
            Ok(self)
        })
    }

    /// Replaces one shell's ordered face set.
    pub fn replace_shell(
        &mut self,
        id: ShellId,
        faces: Vec<FaceId>,
    ) -> Result<&mut Self, EditError> {
        crate::context::strict(|| {
            let data = Arc::make_mut(&mut self.staged.data);
            let Some(slot) = data.shells.get_mut(id.index()) else {
                return Err(EditError::InvalidReference {
                    kind: EntityKind::Shell,
                    index: id.index(),
                });
            };
            *slot = Shell { faces };
            invalidate_model_certificates(data);
            reset_model_caches(data)?;
            Ok(self)
        })
    }

    /// Replaces one solid's outer and void shells.
    pub fn replace_solid(
        &mut self,
        id: SolidId,
        outer: ShellId,
        voids: Vec<ShellId>,
    ) -> Result<&mut Self, EditError> {
        crate::context::strict(|| {
            let data = Arc::make_mut(&mut self.staged.data);
            let Some(slot) = data.solids.get_mut(id.index()) else {
                return Err(EditError::InvalidReference {
                    kind: EntityKind::Solid,
                    index: id.index(),
                });
            };
            *slot = Solid { outer, voids };
            invalidate_model_certificates(data);
            reset_model_caches(data)?;
            Ok(self)
        })
    }

    /// Consume the staged revision and replay validation. Return the
    /// immutable model on success or the validation report on failure.
    pub fn commit(self) -> Result<ArenaModel, EditError> {
        crate::context::strict(|| self.staged.revalidated().map_err(EditError::Validation))
    }
}

/// Warm the bounds and planar contours of an independently staged
/// box. A replacement keeps the table but must clear every cached fact.
#[cfg(test)]
#[test]
fn edit_cache_slots_reused() {
    let (model, _) =
        crate::construction::cuboid(Point3::origin(), Point3::new(2.into(), 2.into(), 2.into()))
            .unwrap();
    let mut edit = model.edit();
    edit.transform(&Matrix4::identity()).unwrap();
    let staged = &edit.staged;
    staged.bounds().unwrap();
    for (face, _) in staged.faces() {
        staged.face_contours(face).unwrap();
    }
    assert!(staged.data.bounds.get().is_some());
    assert!(
        staged
            .data
            .face_contours
            .iter()
            .all(|slot| slot.get().is_some())
    );
    let table = staged.data.face_contours.as_ptr();
    let (id, vertex) = model.vertices().next().unwrap();
    edit.replace_vertex(id, vertex.point().clone()).unwrap();
    let data = &edit.staged.data;
    assert_eq!(data.face_contours.as_ptr(), table);
    assert_eq!(data.face_contours.len(), data.faces.len());
    assert!(data.face_contours.iter().all(|slot| slot.get().is_none()));
    assert!(data.bounds.get().is_none());
    assert_eq!(
        edit.commit().unwrap().to_json().unwrap(),
        model.to_json().unwrap()
    );
}
