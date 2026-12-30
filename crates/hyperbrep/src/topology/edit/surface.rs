//! Cut faces with the spatial curve and operand chart retained by a surface
//! intersection. Open cuts attach to the outer wire. Closed cuts use a seam
//! and a midpoint, with separate periodic rules for whole spheres and caps.

use crate::topology::*;

impl ArenaModel {
    /// Splits a face along one retained exact surface curve.
    ///
    /// The supplied pcurve is materialized without inverse fitting and retains
    /// its affine or angular correspondence to the spatial curve parameter. Curve
    /// endpoints on a trimmed face attach to existing outer-boundary vertices
    /// or split the unique containing canonical edges. A full latitude
    /// divides a whole sphere into caps and can subdivide a cap or a band.
    /// Each half of a closed cut has two opposite uses. Rebuild the
    /// trimmed faces and incidence before publishing the revision.
    pub fn split_face_by_surface_curve(
        &self,
        face_id: FaceId,
        intersection: &SurfaceIntersectionCurve,
        operand: SurfaceIntersectionOperand,
    ) -> Result<(Self, ArenaSurfaceCurveFaceSplit), TopologyEditError> {
        crate::context::strict(|| {
            let curve = intersection.curve();
            let pcurve = intersection.pcurve(operand);
            let face = self
                .face(face_id)
                .ok_or(TopologyEditError::InvalidReference {
                    kind: EntityKind::Face,
                    index: face_id.index(),
                })?;
            let image_certificate = intersection.has_image_certificate_on(
                operand,
                self.surface(face.surface())
                    .expect("validated face surface"),
            );
            if self
                .retained_surface_trace_on_boundary(face_id, intersection, operand)?
                .is_some()
            {
                return Err(TopologyEditError::DegenerateFaceSplit);
            }
            let (start, end) = retained_curve_endpoints(curve)?;
            if self.retained_surface_curve_endpoints_equal(
                face_id,
                intersection,
                operand,
                &start,
                &end,
            )? {
                let (canonical_curve, canonical_pcurve);
                let reversed = curve.reversed()?;
                let (curve, pcurve) =
                    if compare_curve3_exact_data(&curve.exact_data(), &reversed.exact_data())?
                        == std::cmp::Ordering::Greater
                    {
                        canonical_curve = curve.reversed()?;
                        canonical_pcurve = pcurve.reversed()?;
                        (&canonical_curve, &canonical_pcurve)
                    } else {
                        (curve, pcurve)
                    };
                let (model, split) = if face.outer().is_none() {
                    self.split_whole_sphere_by_surface_curve(
                        face_id,
                        curve,
                        pcurve,
                        image_certificate,
                    )?
                } else if self
                    .surface(face.surface)
                    .expect("validated face surface")
                    .kind()
                    == SurfaceKind::Sphere
                    && (!face.inner().is_empty()
                        || self.is_spherical_latitude_wire(
                            face.outer().expect("trimmed face carries outer wire"),
                        )?)
                {
                    self.split_spherical_latitude(face_id, curve, pcurve, image_certificate)?
                } else {
                    self.split_face_by_closed_surface_curve(
                        face_id,
                        curve,
                        pcurve,
                        image_certificate,
                    )?
                };
                return Ok((model, ArenaSurfaceCurveFaceSplit::Closed(split)));
            }
            let Some(_) = face.outer() else {
                return Err(TopologyEditError::WholeSurfaceFace(face_id));
            };
            let materialized = pcurve.materialize()?;
            let correspondence = match materialized.correspondence() {
                SurfacePcurveCorrespondence::Affine { scale, offset } => {
                    ParameterCorrespondence::affine(scale.clone(), offset.clone())?
                }
                SurfacePcurveCorrespondence::AngularSweep { .. } => {
                    ParameterCorrespondence::angular_sweep()
                }
            };
            let (staged, start_vertex, start_edge) = self.attach_surface_curve_split_endpoint(
                face_id,
                Endpoint::Start,
                &start,
                intersection,
                operand,
            )?;
            let (staged, end_vertex, end_edge) = staged.attach_surface_curve_split_endpoint(
                face_id,
                Endpoint::End,
                &end,
                intersection,
                operand,
            )?;
            let (staged, face) = staged.split_face_with_geometry(
                face_id,
                start_vertex,
                end_vertex,
                Some((
                    curve.clone(),
                    Pcurve::new(materialized.curve().clone()),
                    correspondence,
                    image_certificate,
                )),
            )?;
            Ok((
                staged,
                ArenaSurfaceCurveFaceSplit::Open(ArenaCurveFaceSplit {
                    start_edge,
                    end_edge,
                    face,
                }),
            ))
        })
    }

    /// Split a boundaryless sphere with a supported closed trace. Divide the
    /// trace at its parameter midpoint and assemble opposite two-use wires
    /// on the complementary faces. The spherical trim validator admits them.
    pub(in crate::topology) fn split_whole_sphere_by_surface_curve(
        &self,
        face_id: FaceId,
        curve: &Curve3,
        pcurve: &SurfaceIntersectionPcurve,
        image_certificate: bool,
    ) -> Result<(Self, ArenaClosedSurfaceCurveFaceSplit), TopologyEditError> {
        let face = self
            .face(face_id)
            .ok_or(TopologyEditError::InvalidReference {
                kind: EntityKind::Face,
                index: face_id.index(),
            })?
            .clone();
        if !face.is_whole_surface()
            || self
                .surface(face.surface)
                .expect("validated whole-face surface")
                .kind()
                != SurfaceKind::Sphere
        {
            return Err(TopologyEditError::WholeSurfaceFace(face_id));
        }
        let start = curve.start()?;
        let end = curve.end()?;
        if exact_point_order(&start, &end)? != std::cmp::Ordering::Equal {
            return Err(TopologyEditError::DegenerateFaceSplit);
        }
        let midpoint = ((curve.domain().represented_start()?
            + curve.domain().represented_end()?)
            / Real::from(2))
        .map_err(GeometryError::Numeric)?;
        let midpoint_point = curve.evaluate_real(&midpoint)?;
        if exact_point_order(&start, &midpoint_point)? == std::cmp::Ordering::Equal {
            return Err(TopologyEditError::DegenerateFaceSplit);
        }

        let ranges = [
            (curve.domain().represented_start()?, &midpoint),
            (&midpoint, curve.domain().represented_end()?),
        ];
        let mut halves = Vec::with_capacity(2);
        for (range_start, range_end) in ranges {
            let spatial = curve.subcurve(range_start, range_end)?;
            let retained =
                pcurve.subcurve(&range_start.clone().into(), &range_end.clone().into())?;
            let materialized = retained.materialize()?;
            let forward_pcurve = Pcurve::new(materialized.curve().clone());
            let reverse_pcurve = forward_pcurve.reversed()?;
            let (forward_correspondence, reverse_correspondence) = match materialized
                .correspondence()
            {
                SurfacePcurveCorrespondence::Affine { scale, offset } => {
                    let source_span = range_end - range_start;
                    let spatial_span = spatial.domain().represented_end()?
                        - spatial.domain().represented_start()?;
                    let domain_scale =
                        (spatial_span / source_span).map_err(GeometryError::Numeric)?;
                    let edge_scale = &domain_scale * scale;
                    let edge_offset = spatial.domain().represented_start()?
                        + &domain_scale * (offset - range_start);
                    (
                        ParameterCorrespondence::affine(edge_scale.clone(), edge_offset.clone())?,
                        ParameterCorrespondence::affine(
                            -edge_scale.clone(),
                            edge_scale
                                * (forward_pcurve.represented_start()?
                                    + forward_pcurve.represented_end()?)
                                + edge_offset,
                        )?,
                    )
                }
                SurfacePcurveCorrespondence::AngularSweep { .. } => (
                    ParameterCorrespondence::angular_sweep(),
                    ParameterCorrespondence::angular_sweep(),
                ),
            };
            halves.push((
                spatial,
                forward_pcurve,
                forward_correspondence,
                reverse_pcurve,
                reverse_correspondence,
            ));
        }

        let mut staged = self.clone();
        let data = Arc::make_mut(&mut staged.data);
        let seam_vertex = VertexId::from_index(data.vertices.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Vertex))?;
        data.vertices.push(Vertex {
            point: (start.clone()).into(),
        });
        let midpoint_vertex = VertexId::from_index(data.vertices.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Vertex))?;
        data.vertices.push(Vertex {
            point: (midpoint_point).into(),
        });

        let mut edges = Vec::with_capacity(2);
        let mut forward_uses = Vec::with_capacity(2);
        let mut reverse_uses = Vec::with_capacity(2);
        for (index, (spatial, forward, forward_map, reverse, reverse_map)) in
            halves.into_iter().enumerate()
        {
            let curve_id = Curve3Id::from_index(data.curves.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Curve3))?;
            let domain = spatial.domain().clone();
            data.curves.push(spatial);
            let edge = EdgeId::from_index(data.edges.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Edge))?;
            data.edges.push(Edge {
                start: if index == 0 {
                    seam_vertex
                } else {
                    midpoint_vertex
                },
                end: if index == 0 {
                    midpoint_vertex
                } else {
                    seam_vertex
                },
                curve: curve_id,
                domain,
                endpoint_certificate: false,
            });
            edges.push(edge);

            let forward_pcurve = PcurveId::from_index(data.pcurves.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Pcurve))?;
            data.pcurves.push(forward);
            let forward_use = EdgeUseId::from_index(data.edge_uses.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::EdgeUse))?;
            data.edge_uses.push(EdgeUse {
                edge,
                direction: Direction::Forward,
                pcurve: forward_pcurve,
                parameter_correspondence: forward_map,
                image_certificate,
            });
            forward_uses.push(forward_use);

            let reverse_pcurve = PcurveId::from_index(data.pcurves.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Pcurve))?;
            data.pcurves.push(reverse);
            let reverse_use = EdgeUseId::from_index(data.edge_uses.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::EdgeUse))?;
            data.edge_uses.push(EdgeUse {
                edge,
                direction: Direction::Reversed,
                pcurve: reverse_pcurve,
                parameter_correspondence: reverse_map,
                image_certificate,
            });
            reverse_uses.push(reverse_use);
        }
        reverse_uses.reverse();
        let first_wire = WireId::from_index(data.wires.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Wire))?;
        data.wires.push(Wire {
            edge_uses: forward_uses.clone(),
            simplicity_certificate: true,
        });
        let second_wire = WireId::from_index(data.wires.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Wire))?;
        data.wires.push(Wire {
            edge_uses: reverse_uses.clone(),
            simplicity_certificate: true,
        });
        data.faces[face_id.index()].boundary = FaceBoundary::Trimmed {
            outer: first_wire,
            inner: Vec::new(),
        };
        let second_face = FaceId::from_index(data.faces.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Face))?;
        data.faces.push(Face {
            surface: face.surface,
            orientation: face.orientation,
            boundary: FaceBoundary::Trimmed {
                outer: second_wire,
                inner: Vec::new(),
            },
        });
        let shell = self.data.face_shell[face_id.index()];
        let source_position = data.shells[shell.index()]
            .faces
            .iter()
            .position(|candidate| *candidate == face_id)
            .expect("validated face-shell adjacency");
        data.shells[shell.index()]
            .faces
            .insert(source_position + 1, second_face);
        reset_model_caches(data)?;
        let validated = staged
            .revalidated()
            .map_err(TopologyEditError::Validation)?;
        Ok((
            validated,
            ArenaClosedSurfaceCurveFaceSplit {
                seam_vertex,
                midpoint_vertex,
                edges: [edges[0], edges[1]],
                first_edge_uses: [forward_uses[0], forward_uses[1]],
                second_edge_uses: [reverse_uses[0], reverse_uses[1]],
                first_wire,
                second_wire,
                first_face: face_id,
                second_face,
            },
        ))
    }

    /// Divide a polar cap or a full spherical band at a strictly interior
    /// latitude. A band's outer and inner wires are its lower and upper
    /// limits in this chart. Keep the lower part in the source slot.
    /// Reversed faces traverse the new latitude in the opposite direction.
    /// Revalidate both directed images and the periodic trims before return.
    pub(in crate::topology) fn split_spherical_latitude(
        &self,
        face_id: FaceId,
        curve: &Curve3,
        pcurve: &SurfaceIntersectionPcurve,
        image_certificate: bool,
    ) -> Result<(Self, ArenaClosedSurfaceCurveFaceSplit), TopologyEditError> {
        let face = self
            .face(face_id)
            .ok_or(TopologyEditError::InvalidReference {
                kind: EntityKind::Face,
                index: face_id.index(),
            })?;
        let FaceBoundary::Trimmed { outer, inner } = &face.boundary else {
            return Err(TopologyEditError::WholeSurfaceFace(face_id));
        };
        let band = !inner.is_empty();
        let old_wire = self.wire(*outer).expect("validated spherical rim");
        let old_line = self
            .pcurve(
                self.edge_use(old_wire.edge_uses[0])
                    .expect("validated spherical use")
                    .pcurve,
            )
            .expect("validated spherical pcurve")
            .line_segment()
            .ok_or(GeometryError::UnsupportedPcurveContour)?;
        let old_latitude = old_line.start().y().clone();
        let increasing = decided_model_order(compare_reals(
            old_line.end().x(),
            old_line.start().x(),
            crate::STRICT_PREDICATES,
        ))? == std::cmp::Ordering::Greater;
        let outer_is_lower = match face.orientation {
            Orientation::Forward => increasing,
            Orientation::Reversed => !increasing,
        };
        let materialized = pcurve.materialize()?;
        if materialized.curve().family() != CurveFamily2::Line {
            return Err(TopologyEditError::UnsupportedFaceSplitCurve(curve.kind()));
        }
        let new_start = materialized.curve().start();
        let new_end = materialized.curve().end();
        let start_uv = new_start
            .coordinates()
            .ok_or(GeometryError::UnsupportedPcurveContour)?;
        let end_uv = new_end
            .coordinates()
            .ok_or(GeometryError::UnsupportedPcurveContour)?;
        let new_latitude = start_uv.y();
        if !real_values_equal(new_latitude, end_uv.y())? {
            return Err(TopologyEditError::UnsupportedFaceSplitCurve(curve.kind()));
        }
        let relation = decided_model_order(compare_reals(
            new_latitude,
            &old_latitude,
            crate::STRICT_PREDICATES,
        ))?;
        if (outer_is_lower && relation != std::cmp::Ordering::Greater)
            || (!outer_is_lower && relation != std::cmp::Ordering::Less)
        {
            return Err(TopologyEditError::ClosedFaceSplitNotInMaterial { face: face_id });
        }
        if band {
            let (_, high) = self
                .spherical_latitude_range(face_id)?
                .expect("a validated spherical band has two latitude limits");
            if decided_model_order(compare_reals(new_latitude, &high, crate::STRICT_PREDICATES))?
                != std::cmp::Ordering::Less
            {
                return Err(TopologyEditError::ClosedFaceSplitNotInMaterial { face: face_id });
            }
        }

        // The usual 0 to τ chart needs only the retained endpoint signs.
        // A mirrored operand can decrease even on a forward face.
        use hyperreal::RealSign::{Positive, Zero};
        let increasing = match (start_uv.x().immediate_sign(), end_uv.x().immediate_sign()) {
            (Some(Zero), Some(Positive)) => true,
            (Some(Positive), Some(Zero)) => false,
            _ => {
                decided_model_order(compare_reals(
                    end_uv.x(),
                    start_uv.x(),
                    crate::STRICT_PREDICATES,
                ))? == std::cmp::Ordering::Greater
            }
        };
        let forward_bounds_upper = increasing == (face.orientation == Orientation::Forward);

        let start = curve.start()?;
        let midpoint = ((curve.domain().represented_start()?
            + curve.domain().represented_end()?)
            / Real::from(2))
        .map_err(GeometryError::Numeric)?;
        let midpoint_point = curve.evaluate_real(&midpoint)?;
        let ranges = [
            (curve.domain().represented_start()?, &midpoint),
            (&midpoint, curve.domain().represented_end()?),
        ];
        let mut halves = Vec::with_capacity(2);
        for (range_start, range_end) in ranges {
            let spatial = curve.subcurve(range_start, range_end)?;
            let retained =
                pcurve.subcurve(&range_start.clone().into(), &range_end.clone().into())?;
            let materialized = retained.materialize()?;
            let forward_pcurve = Pcurve::new(materialized.curve().clone());
            let reverse_pcurve = forward_pcurve.reversed()?;
            let (forward_correspondence, reverse_correspondence) = match materialized
                .correspondence()
            {
                SurfacePcurveCorrespondence::Affine { scale, offset } => {
                    let source_span = range_end - range_start;
                    let spatial_span = spatial.domain().represented_end()?
                        - spatial.domain().represented_start()?;
                    let domain_scale =
                        (spatial_span / source_span).map_err(GeometryError::Numeric)?;
                    let edge_scale = &domain_scale * scale;
                    let edge_offset = spatial.domain().represented_start()?
                        + &domain_scale * (offset - range_start);
                    (
                        ParameterCorrespondence::affine(edge_scale.clone(), edge_offset.clone())?,
                        ParameterCorrespondence::affine(
                            -edge_scale.clone(),
                            edge_scale
                                * (forward_pcurve.represented_start()?
                                    + forward_pcurve.represented_end()?)
                                + edge_offset,
                        )?,
                    )
                }
                SurfacePcurveCorrespondence::AngularSweep { .. } => (
                    ParameterCorrespondence::angular_sweep(),
                    ParameterCorrespondence::angular_sweep(),
                ),
            };
            halves.push((
                spatial,
                forward_pcurve,
                forward_correspondence,
                reverse_pcurve,
                reverse_correspondence,
            ));
        }

        let mut staged = self.clone();
        let data = Arc::make_mut(&mut staged.data);
        let seam_vertex = VertexId::from_index(data.vertices.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Vertex))?;
        data.vertices.push(Vertex {
            point: (start.clone()).into(),
        });
        let midpoint_vertex = VertexId::from_index(data.vertices.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Vertex))?;
        data.vertices.push(Vertex {
            point: (midpoint_point).into(),
        });
        let mut edges = Vec::with_capacity(2);
        let mut forward_uses = Vec::with_capacity(2);
        let mut reverse_uses = Vec::with_capacity(2);
        for (index, (spatial, forward, forward_map, reverse, reverse_map)) in
            halves.into_iter().enumerate()
        {
            let curve_id = Curve3Id::from_index(data.curves.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Curve3))?;
            let domain = spatial.domain().clone();
            data.curves.push(spatial);
            let edge = EdgeId::from_index(data.edges.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Edge))?;
            data.edges.push(Edge {
                start: if index == 0 {
                    seam_vertex
                } else {
                    midpoint_vertex
                },
                end: if index == 0 {
                    midpoint_vertex
                } else {
                    seam_vertex
                },
                curve: curve_id,
                domain,
                endpoint_certificate: false,
            });
            edges.push(edge);
            let forward_pcurve = PcurveId::from_index(data.pcurves.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Pcurve))?;
            data.pcurves.push(forward);
            let forward_use = EdgeUseId::from_index(data.edge_uses.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::EdgeUse))?;
            data.edge_uses.push(EdgeUse {
                edge,
                direction: Direction::Forward,
                pcurve: forward_pcurve,
                parameter_correspondence: forward_map,
                image_certificate,
            });
            forward_uses.push(forward_use);
            let reverse_pcurve = PcurveId::from_index(data.pcurves.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Pcurve))?;
            data.pcurves.push(reverse);
            let reverse_use = EdgeUseId::from_index(data.edge_uses.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::EdgeUse))?;
            data.edge_uses.push(EdgeUse {
                edge,
                direction: Direction::Reversed,
                pcurve: reverse_pcurve,
                parameter_correspondence: reverse_map,
                image_certificate,
            });
            reverse_uses.push(reverse_use);
        }
        reverse_uses.reverse();
        let forward_wire = WireId::from_index(data.wires.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Wire))?;
        data.wires.push(Wire {
            edge_uses: forward_uses.clone(),
            simplicity_certificate: true,
        });
        let reverse_wire = WireId::from_index(data.wires.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Wire))?;
        data.wires.push(Wire {
            edge_uses: reverse_uses.clone(),
            simplicity_certificate: true,
        });

        // The lower piece has the new rim as its upper limit.
        // A band also keeps the previous upper rim on the second piece.
        let ((first_wire, first_uses), (second_wire, second_uses)) = if forward_bounds_upper {
            ((reverse_wire, reverse_uses), (forward_wire, forward_uses))
        } else {
            ((forward_wire, forward_uses), (reverse_wire, reverse_uses))
        };
        let second_face = FaceId::from_index(data.faces.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Face))?;
        data.faces[face_id.index()].boundary = FaceBoundary::Trimmed {
            outer: if outer_is_lower { *outer } else { first_wire },
            inner: if outer_is_lower {
                crate::reservation::geometry_vec([first_wire])?
            } else {
                Vec::new()
            },
        };
        data.faces.push(Face {
            surface: face.surface,
            orientation: face.orientation,
            boundary: FaceBoundary::Trimmed {
                outer: second_wire,
                inner: if outer_is_lower {
                    crate::reservation::copy_slice(inner)?
                } else {
                    crate::reservation::geometry_vec([*outer])?
                },
            },
        });
        let shell = self.data.face_shell[face_id.index()];
        let source_position = data.shells[shell.index()]
            .faces
            .iter()
            .position(|candidate| *candidate == face_id)
            .expect("validated face-shell adjacency");
        data.shells[shell.index()]
            .faces
            .insert(source_position + 1, second_face);
        reset_model_caches(data)?;
        let validated = staged
            .revalidated()
            .map_err(TopologyEditError::Validation)?;
        Ok((
            validated,
            ArenaClosedSurfaceCurveFaceSplit {
                seam_vertex,
                midpoint_vertex,
                edges: [edges[0], edges[1]],
                first_edge_uses: [first_uses[0], first_uses[1]],
                second_edge_uses: [second_uses[0], second_uses[1]],
                first_wire,
                second_wire,
                first_face: face_id,
                second_face,
            },
        ))
    }

    /// Split a trimmed face by a single closed trace with represented domain
    /// endpoints and a decided, nonzero signed chart area. Assign holes by
    /// their location, then validate the complete nesting on both faces.
    pub(in crate::topology) fn split_face_by_closed_surface_curve(
        &self,
        face_id: FaceId,
        curve: &Curve3,
        pcurve: &SurfaceIntersectionPcurve,
        image_certificate: bool,
    ) -> Result<(Self, ArenaClosedSurfaceCurveFaceSplit), TopologyEditError> {
        let face = self
            .face(face_id)
            .ok_or(TopologyEditError::InvalidReference {
                kind: EntityKind::Face,
                index: face_id.index(),
            })?
            .clone();
        let FaceBoundary::Trimmed { outer, inner } = &face.boundary else {
            return Err(TopologyEditError::WholeSurfaceFace(face_id));
        };
        let start = curve.start()?;
        let end = curve.end()?;
        if exact_point_order(&start, &end)? != std::cmp::Ordering::Equal {
            return Err(TopologyEditError::DegenerateFaceSplit);
        }
        let midpoint = ((curve.domain().represented_start()?
            + curve.domain().represented_end()?)
            / Real::from(2))
        .map_err(GeometryError::Numeric)?;
        let midpoint_point = curve.evaluate_real(&midpoint)?;
        if exact_point_order(&start, &midpoint_point)? == std::cmp::Ordering::Equal {
            return Err(TopologyEditError::DegenerateFaceSplit);
        }

        let materialized_loop = pcurve.materialize()?;
        let loop_path = CurvePath2::try_new(vec![materialized_loop.curve().clone()])
            .map_err(GeometryError::from)?;
        let loop_area = crate::error::classified(
            loop_path
                .boundary_loop()
                .map_err(GeometryError::from)?
                .signed_area(),
        )
        .map_err(GeometryError::from)?;
        let loop_area = resolve_planar_classification(loop_area)?
            .ok_or(GeometryError::UnsupportedPcurveContour)?;
        let area_order = decided_model_order(compare_reals(
            &loop_area,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))?;
        if area_order == std::cmp::Ordering::Equal {
            return Err(TopologyEditError::DegenerateFaceSplit);
        }
        let expected_outer_order = match face.orientation {
            Orientation::Forward => std::cmp::Ordering::Greater,
            Orientation::Reversed => std::cmp::Ordering::Less,
        };
        let interior_forward = area_order == expected_outer_order;

        let loop_start = materialized_loop.curve().start();
        let classify = |path: &CurvePath2,
                        point: &hypercurve::CurvePoint2|
         -> Result<ContourPointLocation, TopologyEditError> {
            match crate::error::classified(path.classify_point(point))
                .map_err(GeometryError::from)?
            {
                Classification::Decided(location) => Ok(location),
                Classification::Uncertain(reason) => {
                    Err(GeometryError::PlanarClassificationUnresolved(reason).into())
                }
            }
        };
        let outer_path = self.build_model_wire_curve_path(*outer)?;
        if classify(&outer_path, &loop_start)? != ContourPointLocation::Inside {
            return Err(TopologyEditError::ClosedFaceSplitNotInMaterial { face: face_id });
        }
        for hole in inner {
            let hole_path = self.build_model_wire_curve_path(*hole)?;
            if classify(&hole_path, &loop_start)? != ContourPointLocation::Outside {
                return Err(TopologyEditError::ClosedFaceSplitNotInMaterial { face: face_id });
            }
        }

        let ranges = [
            (curve.domain().represented_start()?, &midpoint),
            (&midpoint, curve.domain().represented_end()?),
        ];
        let mut halves = Vec::with_capacity(2);
        for (range_start, range_end) in ranges {
            let spatial = curve.subcurve(range_start, range_end)?;
            let retained =
                pcurve.subcurve(&range_start.clone().into(), &range_end.clone().into())?;
            let materialized = retained.materialize()?;
            let forward_pcurve = Pcurve::new(materialized.curve().clone());
            let reverse_pcurve = forward_pcurve.reversed()?;
            let (forward_correspondence, reverse_correspondence) = match materialized
                .correspondence()
            {
                SurfacePcurveCorrespondence::Affine { scale, offset } => {
                    let source_span = range_end - range_start;
                    let spatial_span = spatial.domain().represented_end()?
                        - spatial.domain().represented_start()?;
                    let domain_scale =
                        (spatial_span / source_span).map_err(GeometryError::Numeric)?;
                    let edge_scale = &domain_scale * scale;
                    let edge_offset = spatial.domain().represented_start()?
                        + &domain_scale * (offset - range_start);
                    (
                        ParameterCorrespondence::affine(edge_scale.clone(), edge_offset.clone())?,
                        ParameterCorrespondence::affine(
                            -edge_scale.clone(),
                            edge_scale
                                * (forward_pcurve.represented_start()?
                                    + forward_pcurve.represented_end()?)
                                + edge_offset,
                        )?,
                    )
                }
                SurfacePcurveCorrespondence::AngularSweep { .. } => (
                    ParameterCorrespondence::angular_sweep(),
                    ParameterCorrespondence::angular_sweep(),
                ),
            };
            halves.push((
                spatial,
                forward_pcurve,
                forward_correspondence,
                reverse_pcurve,
                reverse_correspondence,
            ));
        }

        let mut enclosed_inner = Vec::new();
        let mut exterior_inner = Vec::new();
        for hole in inner {
            let hole_path = self.build_model_wire_curve_path(*hole)?;
            let representative = hole_path.start();
            match classify(&loop_path, &representative)? {
                ContourPointLocation::Inside => enclosed_inner.push(*hole),
                ContourPointLocation::Outside => exterior_inner.push(*hole),
                ContourPointLocation::Boundary => {
                    return Err(BuildError::IntersectingFaceWires {
                        first: *outer,
                        second: *hole,
                    }
                    .into());
                }
            }
        }

        let mut staged = self.clone();
        let data = Arc::make_mut(&mut staged.data);
        let seam_vertex = VertexId::from_index(data.vertices.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Vertex))?;
        data.vertices.push(Vertex {
            point: (start.clone()).into(),
        });
        let midpoint_vertex = VertexId::from_index(data.vertices.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Vertex))?;
        data.vertices.push(Vertex {
            point: (midpoint_point).into(),
        });

        let mut edges = Vec::with_capacity(2);
        let mut forward_uses = Vec::with_capacity(2);
        let mut reverse_uses = Vec::with_capacity(2);
        for (index, (spatial, forward, forward_map, reverse, reverse_map)) in
            halves.into_iter().enumerate()
        {
            let curve_id = Curve3Id::from_index(data.curves.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Curve3))?;
            let domain = spatial.domain().clone();
            data.curves.push(spatial);
            let edge = EdgeId::from_index(data.edges.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Edge))?;
            data.edges.push(Edge {
                start: if index == 0 {
                    seam_vertex
                } else {
                    midpoint_vertex
                },
                end: if index == 0 {
                    midpoint_vertex
                } else {
                    seam_vertex
                },
                curve: curve_id,
                domain,
                endpoint_certificate: false,
            });
            edges.push(edge);

            let forward_pcurve = PcurveId::from_index(data.pcurves.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Pcurve))?;
            data.pcurves.push(forward);
            let forward_use = EdgeUseId::from_index(data.edge_uses.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::EdgeUse))?;
            data.edge_uses.push(EdgeUse {
                edge,
                direction: Direction::Forward,
                pcurve: forward_pcurve,
                parameter_correspondence: forward_map,
                image_certificate,
            });
            forward_uses.push(forward_use);

            let reverse_pcurve = PcurveId::from_index(data.pcurves.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Pcurve))?;
            data.pcurves.push(reverse);
            let reverse_use = EdgeUseId::from_index(data.edge_uses.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::EdgeUse))?;
            data.edge_uses.push(EdgeUse {
                edge,
                direction: Direction::Reversed,
                pcurve: reverse_pcurve,
                parameter_correspondence: reverse_map,
                image_certificate,
            });
            reverse_uses.push(reverse_use);
        }
        reverse_uses.reverse();
        let (interior_uses, exterior_uses) = if interior_forward {
            (forward_uses, reverse_uses)
        } else {
            (reverse_uses, forward_uses)
        };

        let exterior_inner_wire = WireId::from_index(data.wires.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Wire))?;
        data.wires.push(Wire {
            edge_uses: exterior_uses.clone(),
            simplicity_certificate: false,
        });
        let interior_outer_wire = WireId::from_index(data.wires.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Wire))?;
        data.wires.push(Wire {
            edge_uses: interior_uses.clone(),
            simplicity_certificate: false,
        });
        exterior_inner.push(exterior_inner_wire);
        data.faces[face_id.index()].boundary = FaceBoundary::Trimmed {
            outer: *outer,
            inner: exterior_inner,
        };
        let second_face = FaceId::from_index(data.faces.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Face))?;
        data.faces.push(Face {
            surface: face.surface,
            orientation: face.orientation,
            boundary: FaceBoundary::Trimmed {
                outer: interior_outer_wire,
                inner: enclosed_inner,
            },
        });
        let shell = self.data.face_shell[face_id.index()];
        let source_position = data.shells[shell.index()]
            .faces
            .iter()
            .position(|candidate| *candidate == face_id)
            .expect("validated face-shell adjacency");
        data.shells[shell.index()]
            .faces
            .insert(source_position + 1, second_face);
        reset_model_caches(data)?;
        // The first descendant has a new hole even though its outer wire
        // kept the same edges. Both descendants need a fresh nesting proof.
        let validated =
            staged.revalidate_edited_wires(&[*outer, exterior_inner_wire, interior_outer_wire])?;
        Ok((
            validated,
            ArenaClosedSurfaceCurveFaceSplit {
                seam_vertex,
                midpoint_vertex,
                edges: [edges[0], edges[1]],
                first_edge_uses: [exterior_uses[0], exterior_uses[1]],
                second_edge_uses: [interior_uses[0], interior_uses[1]],
                first_wire: exterior_inner_wire,
                second_wire: interior_outer_wire,
                first_face: face_id,
                second_face,
            },
        ))
    }
}
