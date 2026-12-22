//! Transport one arena through an invertible affine map. Keep record
//! indices stable, splitting shared chart slots only where required.
//! Publish the new revision only after every required table succeeds.

use crate::GeometryResult;
use crate::geometry::TransformMetric;
use crate::reservation::{
    collect_geometry, copy_slice, geometry_table, push_geometry, reserved_geometry_buffer,
};
use crate::topology::*;

mod affine_prisms;
mod proofs;

#[cfg(test)]
mod tests;

impl ArenaModel {
    /// Scale only the height coordinate of cylindrical and conical line
    /// trims. Keep one variant per source, axial decision and reflection
    /// sum. The first variant keeps the slot and later ones append in use
    /// order. A free record has no axial units and reflects about zero.
    /// Unsupported trims, numeric failures and checked slot exhaustion
    /// abort transport before a model can be published.
    fn transformed_axial_charts(
        &self,
        scale: &Real,
        reflected: bool,
    ) -> Result<(Vec<Pcurve>, Vec<EdgeUse>), GeometryError> {
        let mut pcurves = copy_slice(&self.data.pcurves)?;
        let mut maps =
            geometry_table((0..pcurves.len()).map(|_| Vec::<(bool, Real, PcurveId)>::new()))?;
        let mut uses = reserved_geometry_buffer(self.data.edge_uses.len())?;
        for (index, edge_use) in self.data.edge_uses.iter().enumerate() {
            let face = self.data.wire_face[self.data.edge_use_wire[index].index()];
            let surface = &self.data.surfaces[self.data.faces[face.index()].surface.index()];
            let axial = matches!(surface.kind(), SurfaceKind::Cylinder | SurfaceKind::Cone);
            let sum = if reflected {
                surface.reflection_sum()
            } else {
                Real::zero()
            };
            let source = &self.data.pcurves[edge_use.pcurve.index()];
            let variants = &mut maps[edge_use.pcurve.index()];
            let mut matching = None;
            for (prior_axial, prior_sum, id) in variants.iter() {
                if *prior_axial == axial && prior_sum == &sum {
                    matching = Some(*id);
                    break;
                }
            }
            let pcurve = if let Some(id) = matching {
                id
            } else {
                let value = if axial {
                    source.scaled_axial(scale)?
                } else {
                    source.clone()
                };
                let value = if reflected {
                    value.reflected_and_reversed_x(sum.clone())?
                } else {
                    value
                };
                let id = if variants.is_empty() {
                    pcurves[edge_use.pcurve.index()] = value;
                    edge_use.pcurve
                } else {
                    let id = PcurveId::from_index(pcurves.len())
                        .ok_or(GeometryError::Numeric(hyperreal::Problem::Exhausted))?;
                    push_geometry(&mut pcurves, value)?;
                    id
                };
                push_geometry(variants, (axial, sum, id))?;
                id
            };
            uses.push(EdgeUse {
                edge: edge_use.edge,
                direction: if reflected {
                    edge_use.direction.reversed()
                } else {
                    edge_use.direction
                },
                pcurve,
                parameter_correspondence: if reflected {
                    edge_use
                        .parameter_correspondence
                        .reflected_and_reversed_pcurve(source, &surface.reflection_sum())?
                } else {
                    edge_use.parameter_correspondence.clone()
                },
                image_certificate: edge_use.image_certificate,
            });
        }
        if reflected {
            // No owning chart means no axial scaling. Use the same zero
            // pivot and reversed traversal as a reflection at unit scale.
            for (pcurve, variants) in pcurves.iter_mut().zip(maps) {
                if variants.is_empty() {
                    *pcurve = pcurve.reflected_and_reversed_x(Real::zero())?;
                }
            }
        }
        Ok((pcurves, uses))
    }

    /// Orientation reversal reflects every chart's first coordinate about
    /// its surface's pivot. A pcurve shared by charts with different pivots
    /// gets one transported record per pivot: the first keeps its arena
    /// position and later ones are appended. Records are shared only on a
    /// certified pivot equality; an undecided comparison costs one more
    /// record, which is equally exact.
    fn reflected_charts(
        &self,
        surfaces: &[Surface],
    ) -> Result<(Vec<Pcurve>, Vec<EdgeUse>), GeometryError> {
        let equal = |first: &Real, second: &Real| {
            compare_reals(first, second, crate::STRICT_PREDICATES).value()
                == Some(std::cmp::Ordering::Equal)
        };
        let source_count = self.data.pcurves.len();
        let mut first_pivots = geometry_table((0..source_count).map(|_| None::<Real>))?;
        let mut added = Vec::<(PcurveId, Real)>::new();
        let mut uses = reserved_geometry_buffer(self.data.edge_uses.len())?;
        for (index, edge_use) in self.data.edge_uses.iter().enumerate() {
            let face = self.data.wire_face[self.data.edge_use_wire[index].index()];
            let surface = &surfaces[self.data.faces[face.index()].surface.index()];
            let pivot = surface.reflection_sum();
            let slot = &mut first_pivots[edge_use.pcurve.index()];
            let pcurve = match slot {
                None => {
                    *slot = Some(pivot.clone());
                    edge_use.pcurve
                }
                Some(first) if equal(first, &pivot) => edge_use.pcurve,
                Some(_) => {
                    let position = match added.iter().position(|(source, prior)| {
                        *source == edge_use.pcurve && equal(prior, &pivot)
                    }) {
                        Some(position) => position,
                        None => {
                            push_geometry(&mut added, (edge_use.pcurve, pivot.clone()))?;
                            added.len() - 1
                        }
                    };
                    PcurveId::from_index(source_count + position)
                        .ok_or(GeometryError::Numeric(hyperreal::Problem::Exhausted))?
                }
            };
            uses.push(EdgeUse {
                edge: edge_use.edge,
                direction: edge_use.direction.reversed(),
                pcurve,
                parameter_correspondence: edge_use
                    .parameter_correspondence
                    .reflected_and_reversed_pcurve(
                        &self.data.pcurves[edge_use.pcurve.index()],
                        &pivot,
                    )?,
                image_certificate: edge_use.image_certificate,
            });
        }
        // The two disjoint input arrays both contain nonzero-sized
        // records larger than one byte. Their lengths sum within usize.
        let mut pcurves = reserved_geometry_buffer(source_count + added.len())?;
        // A pcurve no edge uses keeps the zero-pivot reflection.
        for (pcurve, pivot) in self.data.pcurves.iter().zip(first_pivots) {
            pcurves.push(pcurve.reflected_and_reversed_x(pivot.unwrap_or_else(Real::zero))?);
        }
        for (source, pivot) in added {
            pcurves.push(self.data.pcurves[source.index()].reflected_and_reversed_x(pivot)?);
        }
        Ok((pcurves, uses))
    }

    /// Applies one certified invertible affine transform to the entire model.
    ///
    /// Exact curve and surface carriers are rebuilt in arena order. Analytic
    /// lengths and axial surface charts follow a certified similarity scale.
    /// Shared pcurves acquire separate records if owning face charts differ;
    /// edge parameters, topology and source selections retain their meaning.
    /// A reflected chart reverses its wire traversal. Recompute bounds
    /// and planar contours lazily on the new revision. Failed carrier,
    /// chart or storage checks leave the source available for retry.
    pub fn transformed(&self, transform: &Matrix4) -> Result<Self, GeometryError> {
        crate::context::strict(|| {
            let reverses_orientation =
                affine_transform_orientation(transform)? == std::cmp::Ordering::Less;
            self.transformed_with_metric(TransformMetric::new(transform), reverses_orientation)
        })
    }

    /// A certified nonsimilarity requires a different support for cylinder
    /// walls. A failed scale decision alone cannot authorize that conversion.
    pub(super) fn needs_prism_conversion(&self, metric: &TransformMetric<'_>) -> bool {
        self.data
            .surfaces
            .iter()
            .any(|surface| surface.kind() == SurfaceKind::Cylinder)
            && matches!(metric.scale(), Err(GeometryError::UnsupportedTransform))
    }

    /// Return the scale needed for cylinder and cone heights, when present.
    pub(super) fn axial_scale<'a>(
        &self,
        metric: &'a TransformMetric<'_>,
    ) -> Result<Option<&'a Real>, GeometryError> {
        Self::chart_scale(&self.data.surfaces, metric)
    }

    /// Inspect the supports after any prism conversion. Extrusion charts
    /// retain their parameters even when the spatial frame changes length.
    fn chart_scale<'a>(
        surfaces: &[Surface],
        metric: &'a TransformMetric<'_>,
    ) -> GeometryResult<Option<&'a Real>> {
        if surfaces
            .iter()
            .any(|surface| matches!(surface.kind(), SurfaceKind::Cylinder | SurfaceKind::Cone))
        {
            Ok(Some(metric.scale()?))
        } else {
            Ok(None)
        }
    }

    /// Transport a snapshot after the caller has certified the affine map's
    /// orientation and prepared any staged chart owners or prism proofs.
    pub(super) fn transformed_with_metric(
        &self,
        metric: TransformMetric<'_>,
        reverses_orientation: bool,
    ) -> Result<Self, GeometryError> {
        crate::context::strict(|| {
            if self.needs_prism_conversion(&metric) {
                let replacement = self.cylinder_prisms_as_extrusions()?;
                // Repeat the ordinary orientation and metric checks on
                // the new carriers, as for an independently admitted prism.
                let transform = metric.matrix();
                let reflected =
                    affine_transform_orientation(transform)? == std::cmp::Ordering::Less;
                return self.transport(
                    &TransformMetric::new(transform),
                    reflected,
                    &replacement.surfaces,
                    &replacement.converted,
                );
            }
            self.transport(&metric, reverses_orientation, &self.data.surfaces, &[])
        })
    }

    /// Transform the selected supports, then transport the solid proofs
    /// and incidence. Only a converted prism drops analytic cylinder and
    /// revolution proofs. Each other solid retains its original slot.
    fn transport(
        &self,
        metric: &TransformMetric<'_>,
        reverses_orientation: bool,
        supports: &[Surface],
        converted: &[bool],
    ) -> GeometryResult<Self> {
        let transform = metric.matrix();
        let curves = collect_geometry(
            self.data
                .curves
                .iter()
                .map(|curve| curve.transformed_with_metric(metric)),
        )?;
        let vertices = self.transformed_vertices(transform, &curves)?;
        let surfaces = collect_geometry(
            supports
                .iter()
                .map(|surface| surface.transformed(metric, reverses_orientation)),
        )?;
        let axial_scale = Self::chart_scale(supports, metric)?;
        let (pcurves, edge_uses) =
            if let Some(scale) = axial_scale.filter(|scale| *scale != &Real::one()) {
                self.transformed_axial_charts(scale, reverses_orientation)?
            } else if reverses_orientation {
                self.reflected_charts(supports)?
            } else {
                (
                    copy_slice(&self.data.pcurves)?,
                    copy_slice(&self.data.edge_uses)?,
                )
            };
        let certified_cylinders =
            transport_unconverted(&self.data.certified_cylinders, converted, |proof| {
                proof.transformed(metric)
            })?;
        let certified_spheres = transport_proofs(&self.data.certified_spheres, |proof| {
            proof.transformed(metric)
        })?;
        let certified_sphere_pairs =
            transport_proofs(&self.data.certified_sphere_pairs, |proof| {
                proof.transformed(metric)
            })?;
        let certified_tori =
            transport_proofs(&self.data.certified_tori, |proof| proof.transformed(metric))?;
        let certified_revolutions =
            transport_unconverted(&self.data.certified_revolutions, converted, |proof| {
                proof.transformed(metric)
            })?;
        let certified_tensor_graphs =
            transport_proofs(&self.data.certified_tensor_graphs, |proof| {
                proof.transformed(metric, reverses_orientation)
            })?;
        let certified_lofts = transport_proofs(&self.data.certified_lofts, |proof| {
            proof.transformed(transform)
        })?;
        let certified_curve_sweeps =
            transport_proofs(&self.data.certified_curve_sweeps, |proof| {
                proof.transformed(transform)
            })?;
        let certified_cone_frustums =
            transport_proofs(&self.data.certified_cone_frustums, |proof| {
                proof.transformed(metric)
            })?;
        let certified_prisms = transport_proofs(&self.data.certified_prisms, |proof| {
            proof.transformed(transform)
        })?;
        let certified_axial_shells =
            transport_proofs(&self.data.certified_axial_shells, |proof| {
                proof.transformed(transform)
            })?;
        Self::publish_transformed(|| {
            let wires = collect_geometry(self.data.wires.iter().map(|wire| {
                let mut edge_uses = copy_slice(&wire.edge_uses)?;
                if reverses_orientation {
                    edge_uses.reverse();
                }
                Ok::<_, GeometryError>(Wire {
                    edge_uses,
                    simplicity_certificate: wire.simplicity_certificate,
                })
            }))?;
            Ok(ModelData {
                vertices,
                curves,
                pcurves,
                surfaces,
                edges: copy_slice(&self.data.edges)?,
                edge_uses,
                wires,
                faces: collect_geometry(self.data.faces.iter().map(|face| {
                    let boundary = match &face.boundary {
                        FaceBoundary::WholeSurface => FaceBoundary::WholeSurface,
                        FaceBoundary::Trimmed { outer, inner } => FaceBoundary::Trimmed {
                            outer: *outer,
                            inner: copy_slice(inner)?,
                        },
                    };
                    Ok::<_, GeometryError>(Face {
                        surface: face.surface,
                        orientation: face.orientation,
                        boundary,
                    })
                }))?,
                shells: collect_geometry(self.data.shells.iter().map(|shell| {
                    Ok::<_, GeometryError>(Shell {
                        faces: copy_slice(&shell.faces)?,
                    })
                }))?,
                solids: collect_geometry(self.data.solids.iter().map(|solid| {
                    Ok::<_, GeometryError>(Solid {
                        outer: solid.outer,
                        voids: copy_slice(&solid.voids)?,
                    })
                }))?,
                vertex_edges: collect_geometry(
                    self.data.vertex_edges.iter().map(|row| copy_slice(row)),
                )?,
                edge_uses_by_edge: collect_geometry(
                    self.data
                        .edge_uses_by_edge
                        .iter()
                        .map(|row| copy_slice(row)),
                )?,
                edge_use_wire: copy_slice(&self.data.edge_use_wire)?,
                wire_face: copy_slice(&self.data.wire_face)?,
                face_shell: copy_slice(&self.data.face_shell)?,
                shell_solid: copy_slice(&self.data.shell_solid)?,
                solid_certificates_valid: copy_slice(&self.data.solid_certificates_valid)?,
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
                face_contours: geometry_table((0..self.data.faces.len()).map(|_| OnceLock::new()))?,
            })
        })
    }

    /// Finish incidence and publish the new arena only on success. Keep the
    /// full ModelData stack slot out of the deeper carrier and proof calls.
    #[inline(never)]
    fn publish_transformed(
        build: impl FnOnce() -> GeometryResult<ModelData>,
    ) -> GeometryResult<Self> {
        Ok(Self {
            data: Arc::new(build()?),
        })
    }

    /// Map represented coordinates directly. Rebind a selected parameter
    /// to the transformed source when the same curve is in the arena.
    /// As in the source index, the last slot wins for repeated handles.
    /// An external source keeps its own exact transform definition.
    fn transformed_vertices(
        &self,
        transform: &Matrix4,
        curves: &[Curve3],
    ) -> GeometryResult<Vec<Vertex>> {
        let mut sources = None;
        collect_geometry(self.data.vertices.iter().map(|vertex| {
            let point = if let Some(coordinates) = vertex.point.try_coordinates() {
                transform
                    .transform_point3(coordinates)
                    .map_err(GeometryError::Numeric)?
                    .into()
            } else if let Some((source, parameter)) = vertex.point.curve_source() {
                let table = match &mut sources {
                    Some(table) => table,
                    None => {
                        let mut table = crate::reservation::reserved_geometry_map(curves.len())?;
                        for (index, curve) in self.data.curves.iter().enumerate() {
                            table.insert(curve.identity_address(), index);
                        }
                        sources.insert(table)
                    }
                };
                match table.get(&source.identity_address()) {
                    Some(index) => curves[*index].point_at(parameter)?,
                    None => vertex.point.transformed(transform)?,
                }
            } else {
                vertex.point.transformed(transform)?
            };
            Ok(Vertex { point })
        }))
    }
}

/// Preserve the solid slot of every certificate, including proved absences.
fn transport_proofs<T>(
    source: &[Option<T>],
    map: impl Fn(&T) -> GeometryResult<T>,
) -> GeometryResult<Vec<Option<T>>> {
    transport_unconverted(source, &[], map)
}

/// Only the analytic families invalidated by prism conversion pass a
/// nonempty mask. Do not ask a general affine map for a similarity
/// scale on a converted slot. Keep all other failures in source order.
fn transport_unconverted<T>(
    source: &[Option<T>],
    converted: &[bool],
    map: impl Fn(&T) -> GeometryResult<T>,
) -> GeometryResult<Vec<Option<T>>> {
    debug_assert!(converted.is_empty() || converted.len() == source.len());
    collect_geometry(source.iter().enumerate().map(|(i, proof)| {
        if !converted.is_empty() && converted[i] {
            Ok(None)
        } else {
            proof.as_ref().map(&map).transpose()
        }
    }))
}
