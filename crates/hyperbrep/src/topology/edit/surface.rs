//! Cut faces with the spatial curve and operand chart retained by a surface
//! intersection. Open cuts attach to the outer wire. Closed cuts use a seam
//! and a midpoint, with separate periodic rules for whole spheres and caps.

use super::edge::copy_for_extension;
use crate::reservation::{
    collect_geometry, copy_slice, geometry_vec, push_geometry, reserved_geometry_buffer,
};
use crate::topology::*;

/// The two opposed occurrences of one half of a closed cut. Each
/// correspondence maps its directed chart to the same spatial interval.
struct Half {
    /// Restricted 3D carrier in its own canonical chart.
    spatial: Curve3,
    /// Chart and law along increasing spatial parameter.
    forward: (Pcurve, ParameterCorrespondence),
    /// Chart and law in the opposite traversal.
    reverse: (Pcurve, ParameterCorrespondence),
}

/// Boundary assignment after classifying the closed cut on its source face.
enum Division {
    /// Each complementary region terminates at one pole.
    Sphere,
    /// A new rim separates a cap or band into lower and upper regions.
    Latitude {
        /// The old outer wire bounds the lower side of the original region.
        outer_is_lower: bool,
        /// The forward traversal belongs to the upper descendant.
        forward_bounds_upper: bool,
    },
    /// An ordinary closed contour encloses a second face inside the first.
    Interior {
        /// The original traversal bounds the enclosed region.
        interior_forward: bool,
        /// Original holes strictly inside the new contour.
        enclosed_inner: Vec<WireId>,
        /// Original holes outside the new contour.
        exterior_inner: Vec<WireId>,
    },
}

impl Division {
    /// Return the replacement boundary and its sibling in face ID order.
    /// Keep each old rim or hole on the side established by classification.
    /// Propagate a refused copy or extension of an inner wire list.
    fn boundaries(
        self,
        face: &Face,
        first_wire: WireId,
        second_wire: WireId,
    ) -> Result<(FaceBoundary, FaceBoundary), GeometryError> {
        let trimmed = |outer, inner| FaceBoundary::Trimmed { outer, inner };
        Ok(match self {
            Division::Sphere => (
                trimmed(first_wire, Vec::new()),
                trimmed(second_wire, Vec::new()),
            ),
            Division::Latitude { outer_is_lower, .. } => {
                let outer = face.outer().expect("trimmed spherical face");
                if outer_is_lower {
                    (
                        trimmed(outer, geometry_vec([first_wire])?),
                        trimmed(second_wire, copy_slice(face.inner())?),
                    )
                } else {
                    (
                        trimmed(first_wire, Vec::new()),
                        trimmed(second_wire, geometry_vec([outer])?),
                    )
                }
            }
            Division::Interior {
                mut exterior_inner,
                enclosed_inner,
                ..
            } => {
                push_geometry(&mut exterior_inner, first_wire)?;
                (
                    trimmed(
                        face.outer().expect("interior cut on trimmed face"),
                        exterior_inner,
                    ),
                    trimmed(second_wire, enclosed_inner),
                )
            }
        })
    }
}

/// Restrict both charts at the same spatial parameter. Account for the
/// native chart of each new half before composing its affine edge map.
/// Keep angular sweeps directed. A failed restriction, materialization,
/// numeric operation or reservation discards both halves.
fn closed_halves(
    curve: &Curve3,
    pcurve: &SurfaceIntersectionPcurve,
    midpoint: &Real,
) -> Result<Vec<Half>, TopologyEditError> {
    let ranges = [
        (curve.domain().represented_start()?, midpoint),
        (midpoint, curve.domain().represented_end()?),
    ];
    let mut halves = reserved_geometry_buffer(2)?;
    for (range_start, range_end) in ranges {
        let spatial = curve.subcurve(range_start, range_end)?;
        let retained = pcurve.subcurve(&range_start.clone().into(), &range_end.clone().into())?;
        let materialized = retained.materialize()?;
        let forward_pcurve = Pcurve::new(materialized.curve().clone());
        let reverse_pcurve = forward_pcurve.reversed()?;
        let (forward_correspondence, reverse_correspondence) = match materialized.correspondence() {
            SurfacePcurveCorrespondence::Affine { scale, offset } => {
                let source_span = range_end - range_start;
                let spatial_span =
                    spatial.domain().represented_end()? - spatial.domain().represented_start()?;
                let domain_scale = (spatial_span / source_span).map_err(GeometryError::Numeric)?;
                let edge_scale = &domain_scale * scale;
                let edge_offset =
                    spatial.domain().represented_start()? + &domain_scale * (offset - range_start);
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
        halves.push(Half {
            spatial,
            forward: (forward_pcurve, forward_correspondence),
            reverse: (reverse_pcurve, reverse_correspondence),
        });
    }

    Ok(halves)
}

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
    fn split_whole_sphere_by_surface_curve(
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

        let halves = closed_halves(curve, pcurve, &midpoint)?;
        self.stage_closed_cut(
            face_id,
            start,
            midpoint_point,
            halves,
            image_certificate,
            Division::Sphere,
        )
    }

    /// Divide a polar cap or a full spherical band at a strictly interior
    /// latitude. A band's outer and inner wires are its lower and upper
    /// limits in this chart. Keep the lower part in the source slot.
    /// Reversed faces traverse the new latitude in the opposite direction.
    /// Revalidate both directed images and the periodic trims before return.
    fn split_spherical_latitude(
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
        let halves = closed_halves(curve, pcurve, &midpoint)?;
        self.stage_closed_cut(
            face_id,
            start,
            midpoint_point,
            halves,
            image_certificate,
            Division::Latitude {
                outer_is_lower,
                forward_bounds_upper,
            },
        )
    }

    /// Split a trimmed face by a single closed trace with represented domain
    /// endpoints and a decided, nonzero signed chart area. Assign holes by
    /// their location, then validate the complete nesting on both faces.
    fn split_face_by_closed_surface_curve(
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
        let loop_path = CurvePath2::try_new(geometry_vec([materialized_loop.curve().clone()])?)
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

        let halves = closed_halves(curve, pcurve, &midpoint)?;
        let mut enclosed_inner = Vec::new();
        let mut exterior_inner = Vec::new();
        for hole in inner {
            let hole_path = self.build_model_wire_curve_path(*hole)?;
            let representative = hole_path.start();
            match classify(&loop_path, &representative)? {
                ContourPointLocation::Inside => push_geometry(&mut enclosed_inner, *hole)?,
                ContourPointLocation::Outside => push_geometry(&mut exterior_inner, *hole)?,
                ContourPointLocation::Boundary => {
                    return Err(BuildError::IntersectingFaceWires {
                        first: *outer,
                        second: *hole,
                    }
                    .into());
                }
            }
        }

        self.stage_closed_cut(
            face_id,
            start,
            midpoint_point,
            halves,
            image_certificate,
            Division::Interior {
                interior_forward,
                enclosed_inner,
                exterior_inner,
            },
        )
    }

    /// Append a seam, midpoint and two opposite cycles in stable slot
    /// order. Copy only the tables changed by the cut, checking the outer
    /// reservations and each nested ID buffer. Rebuild reverse links and
    /// cold caches through subdivision replay. A new interior loop also
    /// invalidates the original outer wire's nesting proof. No partially
    /// staged arena escapes failure. Scalar and carrier clones may allocate
    /// independently of the topology tables.
    fn stage_closed_cut(
        &self,
        face_id: FaceId,
        start: Point3,
        midpoint_point: Point3,
        halves: Vec<Half>,
        image_certificate: bool,
        division: Division,
    ) -> Result<(Self, ArenaClosedSurfaceCurveFaceSplit), TopologyEditError> {
        let data = &self.data;
        let face = &data.faces[face_id.index()];
        let mut vertices = copy_for_extension(&data.vertices, 2)?;
        let mut curves = copy_for_extension(&data.curves, 2)?;
        let mut pcurves = copy_for_extension(&data.pcurves, 4)?;
        let mut spatial_edges = copy_for_extension(&data.edges, 2)?;
        let mut uses = copy_for_extension(&data.edge_uses, 4)?;
        let seam_vertex = VertexId::from_index(vertices.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Vertex))?;
        vertices.push(Vertex {
            point: start.into(),
        });
        let midpoint_vertex = VertexId::from_index(vertices.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Vertex))?;
        vertices.push(Vertex {
            point: midpoint_point.into(),
        });

        let mut edges = reserved_geometry_buffer(2)?;
        let mut forward_uses = reserved_geometry_buffer(2)?;
        let mut reverse_uses = reserved_geometry_buffer(2)?;
        for (index, half) in halves.into_iter().enumerate() {
            let curve = Curve3Id::from_index(curves.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Curve3))?;
            let domain = half.spatial.domain().clone();
            curves.push(half.spatial);
            let edge = EdgeId::from_index(spatial_edges.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Edge))?;
            let (start, end) = if index == 0 {
                (seam_vertex, midpoint_vertex)
            } else {
                (midpoint_vertex, seam_vertex)
            };
            spatial_edges.push(Edge {
                start,
                end,
                curve,
                domain,
                endpoint_certificate: false,
            });
            edges.push(edge);
            let mut add_use =
                |direction, (chart, parameter_correspondence)| -> Result<_, BuildError> {
                    let pcurve = PcurveId::from_index(pcurves.len())
                        .ok_or(BuildError::CapacityExceeded(EntityKind::Pcurve))?;
                    pcurves.push(chart);
                    let id = EdgeUseId::from_index(uses.len())
                        .ok_or(BuildError::CapacityExceeded(EntityKind::EdgeUse))?;
                    uses.push(EdgeUse {
                        edge,
                        direction,
                        pcurve,
                        parameter_correspondence,
                        image_certificate,
                    });
                    Ok(id)
                };
            forward_uses.push(add_use(Direction::Forward, half.forward)?);
            reverse_uses.push(add_use(Direction::Reversed, half.reverse)?);
        }
        reverse_uses.reverse();

        let validate_outer = if matches!(division, Division::Interior { .. }) {
            face.outer()
        } else {
            None
        };
        let mut wires = reserved_geometry_buffer(
            data.wires
                .len()
                .checked_add(2)
                .ok_or(BuildError::CapacityExceeded(EntityKind::Wire))?,
        )?;
        for (index, wire) in data.wires.iter().enumerate() {
            wires.push(Wire {
                edge_uses: copy_slice(&wire.edge_uses)?,
                simplicity_certificate: wire.simplicity_certificate
                    && validate_outer.map(WireId::index) != Some(index),
            });
        }
        // On an ordinary sheet the new hole always takes the first
        // slot. Latitude wires keep forward then reverse slot order.
        let mut paired = [forward_uses, reverse_uses];
        if matches!(
            division,
            Division::Interior {
                interior_forward: true,
                ..
            }
        ) {
            paired.swap(0, 1);
        }
        let mut add_wire = |edge_uses: Vec<EdgeUseId>| -> Result<_, TopologyEditError> {
            let ids = [edge_uses[0], edge_uses[1]];
            let id = WireId::from_index(wires.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Wire))?;
            wires.push(Wire {
                edge_uses,
                simplicity_certificate: validate_outer.is_none(),
            });
            Ok((id, ids))
        };
        let [first, second] = paired;
        let mut ordered = [add_wire(first)?, add_wire(second)?];
        if matches!(
            division,
            Division::Latitude {
                forward_bounds_upper: true,
                ..
            }
        ) {
            ordered.swap(0, 1);
        }
        let [
            (first_wire, first_edge_uses),
            (second_wire, second_edge_uses),
        ] = ordered;
        let (retained, appended) = division.boundaries(face, first_wire, second_wire)?;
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
            .replay_subdivision(transfer::Subdivision {
                vertices: &vertices,
                curves: &curves,
                pcurves: &pcurves,
                edges: &spatial_edges,
                edge_uses: &uses,
                wires: &wires,
                faces: &faces,
                shells: &shells,
                replacements: &[],
            })
            .map_err(TopologyEditError::Validation)?;
        if let Some(outer) = validate_outer {
            let records =
                Arc::get_mut(&mut validated.data).expect("new subdivision owns its arena");
            for id in [outer, first_wire, second_wire] {
                records.wires[id.index()].simplicity_certificate = true;
            }
        }
        Ok((
            validated,
            ArenaClosedSurfaceCurveFaceSplit {
                seam_vertex,
                midpoint_vertex,
                edges: [edges[0], edges[1]],
                first_edge_uses,
                second_edge_uses,
                first_wire,
                second_wire,
                first_face: face_id,
                second_face,
            },
        ))
    }
}

/// Fail before publishing a new seam if a staged record buffer
/// cannot grow. Reuse the original ball for the exact same cut.
#[cfg(test)]
#[test]
fn closed_cut_storage_retry() {
    let sphere = crate::builder::sphere(5.into()).unwrap();
    let model = sphere.model();
    let face = model.faces().next().unwrap();
    let plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let crate::SurfaceSurfaceIntersection::Curve(trace) =
        face.surface().geometry().intersect_surface(&plane).unwrap()
    else {
        panic!("expected equator")
    };
    let run = || face.split_by_surface_curve(&trace, SurfaceIntersectionOperand::First);
    let text = model.to_json().unwrap();
    use crate::reservation::with_refused_layout;
    for attempt in [
        with_refused_layout::<Half, _>(Some(2), 0, run),
        with_refused_layout::<Vertex, _>(Some(2), 0, run),
        with_refused_layout::<Curve3, _>(Some(2), 0, run),
        with_refused_layout::<Pcurve, _>(Some(4), 0, run),
        with_refused_layout::<Edge, _>(Some(2), 0, run),
        with_refused_layout::<EdgeUse, _>(Some(4), 0, run),
        with_refused_layout::<EdgeId, _>(Some(2), 0, run),
        with_refused_layout::<EdgeUseId, _>(Some(2), 0, run),
        with_refused_layout::<EdgeUseId, _>(Some(2), 1, run),
        with_refused_layout::<Wire, _>(Some(2), 0, run),
        with_refused_layout::<Face, _>(Some(2), 0, run),
        with_refused_layout::<Shell, _>(Some(1), 0, run),
        with_refused_layout::<FaceId, _>(Some(2), 0, run),
    ] {
        assert!(
            matches!(
                attempt,
                Err(TopologyEditError::Geometry(GeometryError::Numeric(
                    hyperreal::Problem::Exhausted
                )))
            ),
            "{:?}",
            attempt.as_ref().err()
        );
        assert_eq!(model.to_json().unwrap(), text);
    }
    // The same records need separate space in the validating builder.
    let validation = with_refused_layout::<EdgeUse, _>(Some(4), 1, run);
    assert!(
        matches!(validation,Err(TopologyEditError::Validation(report)) if matches!(report.errors(), [BuildError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted))]))
    );
    assert_eq!(model.to_json().unwrap(), text);
    let cut = run().unwrap();
    assert_eq!(cut.model().counts().faces, 2);
    let json = cut.model().to_json().unwrap();
    let cold = crate::RawModel::from_json(&json, &crate::ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(cold.to_json().unwrap(), json);
    assert_eq!(
        cold.solids().next().unwrap().volume().unwrap(),
        model.solids().next().unwrap().volume().unwrap()
    );
}
