//! Split a trimmed face between two outer-boundary attachments. The cut
//! creates opposite uses of each new edge. Both resulting outer wires and
//! their assigned holes undergo validation before the result is published.

use super::cut::FaceCut;
use crate::reservation::{geometry_vec, push_geometry, reserved_geometry_buffer};
use crate::topology::*;

/// An open cut between attached vertices. Each variant carries only the
/// input needed to establish its endpoint and image certificates.
pub(super) enum OpenCut<'a> {
    /// Join two existing vertices in the plane of the receiving face.
    Chord,
    /// Keep the native line whose endpoints were just attached to the plane.
    Line(
        /// The original segment, including its spatial parameter domain.
        &'a Curve3,
    ),
    /// One or more oriented pieces in the receiving surface's chart.
    Chain {
        /// Spatial curve, directed chart, parameter law and proof of the
        /// complete image when established on this exact carrier.
        pieces: Vec<(Curve3, Pcurve, ParameterCorrespondence, bool)>,
        /// One exact shared point between each adjacent pair of pieces.
        junctions: Vec<GeometricPoint3>,
    },
}

impl ArenaModel {
    /// Splits a trimmed planar face along one exact straight curve fragment.
    ///
    /// Each fragment endpoint is attached by mathematical identity: an
    /// existing outer-boundary vertex is reused, otherwise the unique
    /// containing canonical edge is split at its exact parameter. Selected
    /// trim bounds are compared in the spatial carrier’s own chart.
    /// The resulting boundary vertices share the supplied line and its exact
    /// plane projection. The chord preconditions of [`ArenaModel::split_face`]
    /// and complete model validation still apply before publication.
    pub fn split_face_by_curve(
        &self,
        face_id: FaceId,
        curve: &Curve3,
    ) -> Result<(Self, ArenaCurveFaceSplit), TopologyEditError> {
        crate::context::strict(|| {
            let face = self
                .face(face_id)
                .ok_or(TopologyEditError::InvalidReference {
                    kind: EntityKind::Face,
                    index: face_id.index(),
                })?;
            let Some(_) = face.outer() else {
                return Err(TopologyEditError::WholeSurfaceFace(face_id));
            };
            let surface = self
                .surface(face.surface)
                .expect("validated face surface ID");
            if surface.kind() != SurfaceKind::Plane {
                return Err(TopologyEditError::UnsupportedFaceSplitSurface(
                    surface.kind(),
                ));
            }
            if curve.kind() != Curve3Kind::Line {
                return Err(TopologyEditError::UnsupportedFaceSplitCurve(curve.kind()));
            }

            let start = curve.start()?;
            let end = curve.end()?;
            let (staged, start_vertex, start_edge) =
                self.attach_face_split_endpoint(face_id, Endpoint::Start, &start)?;
            let (staged, end_vertex, end_edge) =
                staged.attach_face_split_endpoint(face_id, Endpoint::End, &end)?;
            let (staged, face, _) = staged.split_face_with_chain(
                face_id,
                start_vertex,
                end_vertex,
                OpenCut::Line(curve),
            )?;
            Ok((
                staged,
                ArenaCurveFaceSplit {
                    start_edge,
                    end_edge,
                    face,
                },
            ))
        })
    }

    /// Reuse an outer vertex or subdivide its containing edge and every
    /// incident use. Return the new split record only for the interior hit.
    pub(in crate::topology) fn attach_face_split_endpoint(
        &self,
        face_id: FaceId,
        endpoint: Endpoint,
        point: &Point3,
    ) -> Result<(Self, VertexId, Option<ArenaEdgeSplit>), TopologyEditError> {
        match self.locate_face_split_endpoint(face_id, endpoint, point)? {
            FaceSplitEndpointLocation::Vertex(vertex) => Ok((self.clone(), vertex, None)),
            FaceSplitEndpointLocation::Edge {
                edge, parameter, ..
            } => {
                let (staged, split) = self.split_edge(edge, parameter)?;
                Ok((staged, split.vertex, Some(split)))
            }
        }
    }

    /// Search the outer and hole wires for a represented spatial point. A
    /// unique vertex takes precedence over a unique interior edge preimage.
    /// Keep the wire ID for bridge construction and the exact parameter for
    /// subdivision. Compare it in the carrier chart, including selected trim
    /// bounds. An undecided order or refused candidate buffer stops the edit.
    pub(in crate::topology) fn locate_face_boundary_split_endpoint(
        &self,
        face_id: FaceId,
        endpoint: Endpoint,
        point: &Point3,
    ) -> Result<(WireId, FaceSplitEndpointLocation), TopologyEditError> {
        let face = self
            .face(face_id)
            .expect("surface split prevalidates the face");
        let mut boundary_vertices = Vec::<(WireId, VertexId)>::new();
        let mut boundary_edges = Vec::<(WireId, EdgeId)>::new();
        for wire_id in face.boundary_wires() {
            let wire = self.wire(*wire_id).expect("validated face boundary wire");
            for use_id in wire.edge_uses() {
                let edge_use = self.edge_use(*use_id).expect("validated edge use");
                let edge = self.edge(edge_use.edge).expect("validated canonical edge");
                for vertex in [edge.start, edge.end] {
                    if !boundary_vertices.contains(&(*wire_id, vertex)) {
                        push_geometry(&mut boundary_vertices, (*wire_id, vertex))?;
                    }
                }
                if !boundary_edges.contains(&(*wire_id, edge_use.edge)) {
                    push_geometry(&mut boundary_edges, (*wire_id, edge_use.edge))?;
                }
            }
        }
        let mut matching_vertices = Vec::new();
        for (wire, vertex) in boundary_vertices {
            if self
                .vertex(vertex)
                .expect("validated boundary vertex")
                .point
                .coincides_with(&point.clone().into())
                .map_err(BuildError::from)?
            {
                push_geometry(&mut matching_vertices, (wire, vertex))?;
            }
        }
        match matching_vertices.as_slice() {
            [(wire, vertex)] => {
                return Ok((*wire, FaceSplitEndpointLocation::Vertex(*vertex)));
            }
            [] => {}
            _ => {
                return Err(TopologyEditError::FaceSplitEndpointAmbiguous {
                    face: face_id,
                    endpoint,
                });
            }
        }

        let mut locations = Vec::new();
        for (wire, edge_id) in boundary_edges {
            let edge = self.edge(edge_id).expect("validated canonical edge");
            let curve = self.curve(edge.curve).expect("validated edge curve");
            let parameters = match curve.parameters_of(point)? {
                CurveParameterLocation::Parameters(parameters) => parameters,
                CurveParameterLocation::EntireDomain => {
                    return Err(TopologyEditError::FaceSplitEndpointAmbiguous {
                        face: face_id,
                        endpoint,
                    });
                }
                CurveParameterLocation::Components(_) => {
                    return Err(GeometryError::UnsupportedParameterLocation.into());
                }
                CurveParameterLocation::None => continue,
            };
            for parameter in parameters {
                if edge.domain.contains(&parameter)?
                    && parameter.compare(edge.domain.start())? == std::cmp::Ordering::Greater
                    && parameter.compare(edge.domain.end())? == std::cmp::Ordering::Less
                {
                    push_geometry(
                        &mut locations,
                        (
                            wire,
                            FaceSplitEndpointLocation::Edge {
                                edge: edge_id,
                                parameter,
                                pcurve_split: None,
                            },
                        ),
                    )?;
                }
            }
        }
        match locations.len() {
            1 => Ok(locations.pop().expect("one boundary location")),
            0 => Err(TopologyEditError::FaceSplitEndpointNotOnOuterBoundary {
                face: face_id,
                endpoint,
            }),
            _ => Err(TopologyEditError::FaceSplitEndpointAmbiguous {
                face: face_id,
                endpoint,
            }),
        }
    }

    /// Locate the unique outer vertex or strictly interior edge preimage.
    /// A failed coincidence, inverse or required trim comparison propagates.
    /// Either certified trim bound can independently exclude a preimage.
    /// Compare selected parameters directly. A resource failure still stops
    /// the edit even if the other bound excludes the candidate.
    /// Candidate buffers grow with distinct boundary IDs and matching
    /// preimages. Refused growth aborts the search even after a match.
    pub(in crate::topology) fn locate_face_split_endpoint(
        &self,
        face_id: FaceId,
        endpoint: Endpoint,
        point: &Point3,
    ) -> Result<FaceSplitEndpointLocation, TopologyEditError> {
        let face = self
            .face(face_id)
            .expect("curve-driven split prevalidates the face");
        let outer = face
            .outer()
            .expect("curve-driven split prevalidates a trimmed face");
        let wire = self.wire(outer).expect("validated face outer wire");
        let mut boundary_vertices = Vec::new();
        let mut boundary_edges = Vec::new();
        for use_id in wire.edge_uses() {
            let edge_use = self.edge_use(*use_id).expect("validated edge use");
            let edge = self.edge(edge_use.edge).expect("validated canonical edge");
            for vertex in [edge.start, edge.end] {
                if !boundary_vertices.contains(&vertex) {
                    push_geometry(&mut boundary_vertices, vertex)?;
                }
            }
            if !boundary_edges.contains(&edge_use.edge) {
                push_geometry(&mut boundary_edges, edge_use.edge)?;
            }
        }
        let mut matching_vertices = Vec::new();
        for vertex in boundary_vertices {
            if self
                .vertex(vertex)
                .expect("validated boundary vertex")
                .point
                .coincides_with(&point.clone().into())?
            {
                push_geometry(&mut matching_vertices, vertex)?;
            }
        }
        match matching_vertices.as_slice() {
            [vertex] => return Ok(FaceSplitEndpointLocation::Vertex(*vertex)),
            [] => {}
            _ => {
                return Err(TopologyEditError::FaceSplitEndpointAmbiguous {
                    face: face_id,
                    endpoint,
                });
            }
        }

        let mut locations = Vec::new();
        for edge_id in boundary_edges {
            let edge = self.edge(edge_id).expect("validated canonical edge");
            let curve = self.curve(edge.curve).expect("validated edge curve");
            let parameters = match curve.parameters_of(point)? {
                CurveParameterLocation::Parameters(parameters) => parameters,
                CurveParameterLocation::EntireDomain => {
                    return Err(TopologyEditError::FaceSplitEndpointAmbiguous {
                        face: face_id,
                        endpoint,
                    });
                }
                CurveParameterLocation::Components(_) => {
                    return Err(GeometryError::UnsupportedParameterLocation.into());
                }
                CurveParameterLocation::None => continue,
            };
            for parameter in parameters {
                let after_start = parameter.compare(edge.domain.start());
                let before_end = parameter.compare(edge.domain.end());
                match (after_start, before_end) {
                    (Err(error), _) | (_, Err(error)) if error.is_resource_failure() => {
                        return Err(error.into());
                    }
                    (Ok(std::cmp::Ordering::Less | std::cmp::Ordering::Equal), _)
                    | (_, Ok(std::cmp::Ordering::Greater | std::cmp::Ordering::Equal)) => {}
                    (Ok(_), Ok(_)) => push_geometry(&mut locations, (edge_id, parameter))?,
                    (Err(error), _) | (_, Err(error)) => return Err(error.into()),
                }
            }
        }
        match locations.len() {
            0 => Err(TopologyEditError::FaceSplitEndpointNotOnOuterBoundary {
                face: face_id,
                endpoint,
            }),
            1 => {
                let (edge, parameter) = locations.pop().expect("one exact edge location");
                Ok(FaceSplitEndpointLocation::Edge {
                    edge,
                    parameter,
                    pcurve_split: None,
                })
            }
            _ => Err(TopologyEditError::FaceSplitEndpointAmbiguous {
                face: face_id,
                endpoint,
            }),
        }
    }

    /// Splits one trimmed planar face between two nonadjacent outer-boundary
    /// vertices with an exact straight chord.
    ///
    /// The source face and outer-wire IDs are retained for the first result.
    /// The chord is one canonical edge with two opposite face-local uses.
    /// Existing holes are assigned to exactly one result by certified contour
    /// classification. The owning shell is updated, then the complete snapshot
    /// is replayed through [`ArenaModelBuilder`] before publication.
    pub fn split_face(
        &self,
        face_id: FaceId,
        start: VertexId,
        end: VertexId,
    ) -> Result<(Self, ArenaFaceSplit), TopologyEditError> {
        crate::context::strict(|| {
            let (model, split, _) =
                self.split_face_with_chain(face_id, start, end, OpenCut::Chord)?;
            Ok((model, split))
        })
    }

    /// Cut from one unambiguous outer vertex to another. A supplied chain
    /// can connect adjacent vertices. A straight planar chord requires
    /// nonadjacent vertices. Return the first edge and its uses in the split
    /// record and all new edges in traversal order. Refused paths or topology
    /// buffers discard the edit. Both outer cycles must pass validation,
    /// including the assignment of old holes to the two new regions.
    pub(super) fn split_face_with_chain(
        &self,
        face_id: FaceId,
        start: VertexId,
        end: VertexId,
        cut: OpenCut<'_>,
    ) -> Result<(Self, ArenaFaceSplit, Vec<EdgeId>), TopologyEditError> {
        if let OpenCut::Chain { pieces, junctions } = &cut
            && pieces.len().checked_sub(1) != Some(junctions.len())
        {
            return Err(TopologyEditError::DegenerateFaceSplit);
        }
        let face = self
            .face(face_id)
            .ok_or(TopologyEditError::InvalidReference {
                kind: EntityKind::Face,
                index: face_id.index(),
            })?;
        for vertex in [start, end] {
            if self.vertex(vertex).is_none() {
                return Err(TopologyEditError::InvalidReference {
                    kind: EntityKind::Vertex,
                    index: vertex.index(),
                });
            }
        }
        let (outer, inner) = match &face.boundary {
            FaceBoundary::WholeSurface => {
                return Err(TopologyEditError::WholeSurfaceFace(face_id));
            }
            FaceBoundary::Trimmed { outer, inner } => (*outer, inner),
        };
        let surface = self
            .surface(face.surface)
            .expect("validated face surface ID");
        let authored_curve = matches!(cut, OpenCut::Chain { .. });
        // Endpoint attachment already proved incidence with the supplied
        // native line. Retaining that source preserves the proof even when
        // the shared boundary vertices have no independent coordinate view.
        let endpoint_certificate = !matches!(cut, OpenCut::Chord);
        if !authored_curve && surface.kind() != SurfaceKind::Plane {
            return Err(TopologyEditError::UnsupportedFaceSplitSurface(
                surface.kind(),
            ));
        }
        let outer_uses = self
            .wire(outer)
            .expect("validated face outer-wire ID")
            .edge_uses();
        let directed_start = |edge_use_id: EdgeUseId| {
            let edge_use = self
                .edge_use(edge_use_id)
                .expect("validated wire edge-use ID");
            let edge = self
                .edge(edge_use.edge)
                .expect("validated edge-use edge ID");
            match edge_use.direction {
                Direction::Forward => edge.start,
                Direction::Reversed => edge.end,
            }
        };
        let unique_boundary_index = |vertex: VertexId| -> Result<usize, TopologyEditError> {
            let mut matches = outer_uses
                .iter()
                .enumerate()
                .filter_map(|(index, edge_use)| {
                    (directed_start(*edge_use) == vertex).then_some(index)
                });
            if let (Some(index), None) = (matches.next(), matches.next()) {
                Ok(index)
            } else {
                Err(TopologyEditError::VertexNotOnOuterBoundary {
                    face: face_id,
                    vertex,
                })
            }
        };
        let start_index = unique_boundary_index(start)?;
        let end_index = unique_boundary_index(end)?;
        let use_count = outer_uses.len();
        let forward_distance = if end_index >= start_index {
            end_index - start_index
        } else {
            use_count - (start_index - end_index)
        };
        if start == end
            || (!authored_curve && (forward_distance <= 1 || forward_distance + 1 >= use_count))
            || (authored_curve && forward_distance == 0)
        {
            return Err(TopologyEditError::DegenerateFaceSplit);
        }
        let (pieces, junctions) = match cut {
            OpenCut::Chain { pieces, junctions } => (pieces, junctions),
            OpenCut::Line(curve) => {
                let projected = SurfaceIntersectionCurve::on_plane(curve.clone(), surface)?;
                let projected = projected.first_pcurve().materialize()?;
                let (scale, offset) = projected
                    .correspondence()
                    .affine_coefficients()
                    .ok_or(GeometryError::UnsupportedPcurveContour)?;
                (
                    geometry_vec([(
                        curve.clone(),
                        Pcurve::new(projected.curve().clone()),
                        ParameterCorrespondence::affine(scale.clone(), offset.clone())?,
                        // Both attached endpoints lie on the validated plane.
                        // The supplied line is affine, and its exact projection
                        // therefore certifies the whole image on that plane.
                        true,
                    )])?,
                    Vec::new(),
                )
            }
            OpenCut::Chord => (
                geometry_vec([{
                    let pcurve_start =
                        |edge_use_id: EdgeUseId| -> Result<CurvePoint2, GeometryError> {
                            let edge_use = self
                                .edge_use(edge_use_id)
                                .expect("validated wire edge-use ID");
                            let pcurve = self
                                .pcurve(edge_use.pcurve)
                                .expect("validated edge-use pcurve ID");
                            if let Some(point) = pcurve.curve().start().coordinates() {
                                return Ok(point.clone());
                            }
                            // The validated edge use identifies this UV with
                            // the same shared spatial endpoint. A regular
                            // plane chart can recover its exact coordinates
                            // without materializing the source path parameter.
                            let origin = surface
                                .plane_origin()
                                .ok_or(GeometryError::UnsupportedPcurveContour)?;
                            let (u, v) = surface
                                .plane_directions()
                                .expect("plane origin has directions");
                            let edge = self.edge(edge_use.edge).expect("validated edge");
                            let vertex = match edge_use.direction {
                                Direction::Forward => edge.start,
                                Direction::Reversed => edge.end,
                            };
                            let spatial = self
                                .vertex(vertex)
                                .expect("validated endpoint")
                                .represented_point()?;
                            let point = crate::geometry::project_point_to_plane_frame(
                                origin, u, v, spatial,
                            )?;
                            Ok(CurvePoint2::new(point.x, point.y))
                        };
                    let start_uv = pcurve_start(outer_uses[start_index])?;
                    let end_uv = pcurve_start(outer_uses[end_index])?;
                    let start_point = self
                        .vertex(start)
                        .expect("outer-boundary vertex resolves")
                        .represented_point()?
                        .clone();
                    let end_point = self
                        .vertex(end)
                        .expect("outer-boundary vertex resolves")
                        .represented_point()?
                        .clone();
                    (
                        Curve3::line(start_point, end_point)?,
                        Pcurve::new(
                            Curve2::try_from(
                                LineSeg2::try_new(start_uv, end_uv).map_err(GeometryError::from)?,
                            )
                            .map_err(crate::GeometryError::from)?,
                        ),
                        ParameterCorrespondence::identity(),
                        // The source boundary edge uses already certify both
                        // parameter-space endpoints against these shared
                        // vertices. A planar surface and both authored lines
                        // are affine, so those endpoint certificates prove
                        // the complete chord image.
                        true,
                    )
                }])?,
                Vec::new(),
            ),
        };

        // Each old boundary arc returns along one occurrence of the chain.
        // Reserve the complete paths, including their new uses, before writing.
        let path = |from: usize, count: usize| -> Result<Vec<EdgeUseId>, TopologyEditError> {
            let total = count
                .checked_add(pieces.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::EdgeUse))?;
            let mut uses = reserved_geometry_buffer(total)?;
            uses.extend(outer_uses.iter().cycle().skip(from).take(count).copied());
            Ok(uses)
        };
        let mut first_path = path(start_index, forward_distance)?;
        let mut second_path = path(end_index, use_count - forward_distance)?;
        let mut cut = FaceCut::new(self, junctions.len(), pieces.len())?;
        let mut chain_edges = reserved_geometry_buffer(pieces.len())?;
        let mut junctions = junctions.into_iter();
        let mut from = start;
        for (curve, chart, map, image_certificate) in pieces {
            let to = match junctions.next() {
                Some(point) => cut.vertex(point)?,
                None => end,
            };
            let reverse = (chart.reversed()?, map.reversed_pcurve(&chart)?);
            let edge = cut.edge(from, to, curve, endpoint_certificate)?;
            chain_edges.push(edge);
            first_path.push(cut.edge_use(edge, Direction::Reversed, reverse, image_certificate)?);
            second_path.push(cut.edge_use(
                edge,
                Direction::Forward,
                (chart, map),
                image_certificate,
            )?);
            from = to;
        }
        let edge = chain_edges[0];
        let first_use = first_path[forward_distance];
        let second_use = second_path[use_count - forward_distance];
        first_path[forward_distance..].reverse();
        let mut wires = cut.wires(1, Some((outer, first_path)))?;
        let second_wire = WireId::from_index(wires.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Wire))?;
        wires.push(Wire {
            edge_uses: second_path,
            simplicity_certificate: false,
        });

        let mut first_inner = Vec::new();
        let mut second_inner = Vec::new();
        if !inner.is_empty() {
            let first_path = cut.path(&wires[outer.index()], Some(surface))?;
            let second_path = cut.path(&wires[second_wire.index()], None)?;
            for &wire in inner {
                // The hole's exact curve path, which also admits generated
                // pcurves that have no line/arc contour.
                let representative = self.build_model_wire_curve_path(wire)?.start();
                let classify = |path: &CurvePath2| -> Result<bool, TopologyEditError> {
                    match crate::error::classified(path.classify_point(&representative))
                        .map_err(GeometryError::from)?
                    {
                        Classification::Decided(ContourPointLocation::Inside) => Ok(true),
                        Classification::Decided(ContourPointLocation::Outside) => Ok(false),
                        Classification::Decided(ContourPointLocation::Boundary) => {
                            Err(BuildError::IntersectingFaceWires {
                                first: outer,
                                second: wire,
                            }
                            .into())
                        }
                        Classification::Uncertain(reason) => {
                            Err(GeometryError::PlanarClassificationUnresolved(reason).into())
                        }
                    }
                };
                let in_first = classify(&first_path)?;
                let in_second = classify(&second_path)?;
                match (in_first, in_second) {
                    (true, false) => push_geometry(&mut first_inner, wire)?,
                    (false, true) => push_geometry(&mut second_inner, wire)?,
                    _ => {
                        return Err(BuildError::IntersectingFaceWires {
                            first: outer,
                            second: wire,
                        }
                        .into());
                    }
                }
            }
        }
        // Endpoint incidence alone cannot rule out a crossing between
        // attachments. Require fresh simplicity and nesting on both paths.
        let (validated, second_face) = cut.finish(
            face_id,
            wires,
            FaceBoundary::Trimmed {
                outer,
                inner: first_inner,
            },
            FaceBoundary::Trimmed {
                outer: second_wire,
                inner: second_inner,
            },
            &[outer, second_wire],
        )?;
        Ok((
            validated,
            ArenaFaceSplit {
                edge,
                edge_uses: [first_use, second_use],
                first_wire: outer,
                second_wire,
                first_face: face_id,
                second_face,
            },
            chain_edges,
        ))
    }
}
