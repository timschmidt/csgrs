//! Partition trimmed faces by spatial lines or retained surface-intersection
//! traces. Each retained split has its own before and after snapshots. Shared
//! endpoints can join traces into a single edit with one record per piece.

mod chains;
use crate::reservation::{
    geometry_vec, push_geometry, reserve_geometry_slot, reserved_geometry_buffer,
};
use crate::topology::*;
use chains::{Incidence, TraceEnd, closed_trace_chains, open_trace_chains};

/// A segment or chain can attach only if both endpoints belong to this
/// descendant. A proved miss rules it out even if the other endpoint is
/// geometrically ambiguous. Work and storage failures at either end must
/// reach the caller before a different descendant can be considered.
fn endpoints_attach(
    start: Result<FaceSplitEndpointLocation, TopologyEditError>,
    end: Result<FaceSplitEndpointLocation, TopologyEditError>,
) -> Result<bool, TopologyEditError> {
    let stopped = |error: &TopologyEditError| {
        matches!(
            error,
            TopologyEditError::Geometry(cause) | TopologyEditError::Build(BuildError::Geometry(cause))
                if cause.is_resource_failure()
        )
    };
    match (start, end) {
        (Ok(_), Ok(_)) => Ok(true),
        (Err(error), _) if stopped(&error) => Err(error),
        (_, Err(error)) if stopped(&error) => Err(error),
        (Err(TopologyEditError::FaceSplitEndpointNotOnOuterBoundary { .. }), _)
        | (_, Err(TopologyEditError::FaceSplitEndpointNotOnOuterBoundary { .. })) => Ok(false),
        (Err(error), _) | (_, Err(error)) => Err(error),
    }
}

impl ArenaFaceTracePartition {
    /// Record one untrimmed path member against the two revisions of its
    /// edit. All three result buffers must be available before publication.
    fn single(
        trace: &OrderedSurfaceCurveTrace,
        split: ArenaSurfaceCurveFaceSplit,
        before: ArenaModel,
        after: ArenaModel,
    ) -> Result<Self, GeometryError> {
        Ok(Self {
            source_index: trace.source_index,
            segments: geometry_vec([trace.intersection.curve().clone()])?,
            splits: geometry_vec([split])?,
            boundary: None,
            snapshots: geometry_vec([(before, after)])?,
        })
    }
}

impl ArenaModel {
    /// Deterministically partitions one face by retained exact
    /// surface-intersection curves.
    ///
    /// Curves use their retained exact data as a canonical ordering key when
    /// that comparison is certifiable. Otherwise their stable authored order
    /// and direction are retained; ordering is not a geometric predicate.
    /// Individual open segments attach to one current descendant. Uncrossed
    /// pieces may form one atomic chain or loop, and complete boundary overlaps
    /// retain their proof revision without splitting. The selected operand pcurve is
    /// materialized without inverse fitting, and every new edge remains
    /// identity-shared by its descendants.
    ///
    /// At interior endpoint branches, propose connected paths in trace
    /// order and expose each validated path to later cuts. A shared pair
    /// of endpoints can require chart classification at a chain junction.
    /// This does not admit an arbitrary graph with no boundary attachments.
    ///
    /// An incomplete intersection preserves a planar reason, preferring
    /// resource failure over geometric uncertainty. A failed reservation
    /// in endpoint selection stops the partition before publication.
    pub fn split_face_by_surface_curves(
        &self,
        face_id: FaceId,
        curves: &[SurfaceIntersectionCurve],
        operand: SurfaceIntersectionOperand,
    ) -> Result<(Self, ArenaFacePartition), TopologyEditError> {
        crate::context::strict(|| {
            self.face(face_id)
                .ok_or(TopologyEditError::InvalidReference {
                    kind: EntityKind::Face,
                    index: face_id.index(),
                })?;
            let mut boundary_traces = Vec::new();
            let mut ordered = reserved_geometry_buffer(curves.len())?;
            for (source_index, intersection) in curves.iter().enumerate() {
                if let Some(boundary) =
                    self.retained_surface_trace_on_boundary(face_id, intersection, operand)?
                {
                    push_geometry(
                        &mut boundary_traces,
                        ArenaFaceTracePartition {
                            source_index,
                            segments: geometry_vec([intersection.curve().clone()])?,
                            splits: Vec::new(),
                            boundary: Some(boundary),
                            snapshots: Vec::new(),
                        },
                    )?;
                    continue;
                }
                let reversed = intersection.reversed()?;
                let intersection = match compare_curve3_exact_data(
                    &intersection.curve().exact_data(),
                    &reversed.curve().exact_data(),
                ) {
                    Ok(std::cmp::Ordering::Greater) => reversed,
                    Ok(_) | Err(GeometryError::PredicateUnresolved { .. }) => intersection.clone(),
                    Err(error) => return Err(error.into()),
                };
                let trace = OrderedSurfaceCurveTrace {
                    source_index,
                    exact_key: intersection.curve().clone(),
                    intersection,
                };
                let mut insertion = ordered.len();
                while insertion > 0
                    && compare_ordered_surface_curve_traces(&trace, &ordered[insertion - 1])?
                        == std::cmp::Ordering::Less
                {
                    insertion -= 1;
                }
                if insertion > 0
                    && compare_ordered_surface_curve_traces(&trace, &ordered[insertion - 1])?
                        == std::cmp::Ordering::Equal
                {
                    return Err(TopologyEditError::DuplicateFaceSplitTrace {
                        first: ordered[insertion - 1].source_index,
                        second: source_index,
                    });
                }
                if insertion < ordered.len()
                    && compare_ordered_surface_curve_traces(&trace, &ordered[insertion])?
                        == std::cmp::Ordering::Equal
                {
                    return Err(TopologyEditError::DuplicateFaceSplitTrace {
                        first: ordered[insertion].source_index,
                        second: source_index,
                    });
                }
                ordered.insert(insertion, trace);
            }
            // Every trace keeps its source chart, including selected ends
            // and selected interior crossings. Native intervals still use
            // their established rebased subdivision when represented.
            let mut split_parameters = reserved_geometry_buffer(ordered.len())?;
            for trace in &ordered {
                let domain = trace.intersection.curve().domain();
                split_parameters.push(geometry_vec([
                    domain.start().clone(),
                    domain.end().clone(),
                ])?);
            }
            let mut endpoint_adjacency = reserved_geometry_buffer(ordered.len())?;
            endpoint_adjacency.resize_with(ordered.len(), Incidence::default);
            let mut no_interior_contacts = reserved_geometry_buffer(ordered.len())?;
            no_interior_contacts.resize(ordered.len(), true);
            let mut boundary_junctions = reserved_geometry_buffer(ordered.len())?;
            boundary_junctions.resize(ordered.len(), [false; 2]);
            let mut materialized = reserved_geometry_buffer(ordered.len())?;
            for trace in &ordered {
                materialized.push(trace.intersection.pcurve(operand).materialize()?);
            }
            for first_index in 0..ordered.len() {
                for second_index in (first_index + 1)..ordered.len() {
                    let relation = materialized[first_index]
                        .curve()
                        .intersect_curve(materialized[second_index].curve())
                        .map_err(GeometryError::from)?;
                    if let Some(error) = GeometryError::from_intersection_blockers(&relation) {
                        return Err(error.into());
                    }
                    if !relation.overlaps().is_empty() {
                        return Err(TopologyEditError::OverlappingFaceSplitTraces {
                            first: ordered[first_index].source_index,
                            second: ordered[second_index].source_index,
                        });
                    }
                    for contact in relation.contacts() {
                        let first_parameter = resolve_planar_classification(
                            crate::error::classified(contact.first().parameter())
                                .map_err(GeometryError::from)?,
                        )?;
                        let second_parameter = resolve_planar_classification(
                            crate::error::classified(contact.second().parameter())
                                .map_err(GeometryError::from)?,
                        )?;
                        let first_spatial =
                            materialized[first_index].spatial_parameter_at(&first_parameter)?;
                        if !ordered[first_index]
                            .intersection
                            .curve()
                            .domain()
                            .contains(&first_spatial)?
                        {
                            return Err(GeometryError::UnsupportedIntersection.into());
                        }
                        let second_spatial =
                            materialized[second_index].spatial_parameter_at(&second_parameter)?;
                        if !ordered[second_index]
                            .intersection
                            .curve()
                            .domain()
                            .contains(&second_spatial)?
                        {
                            return Err(GeometryError::UnsupportedIntersection.into());
                        }
                        let endpoint =
                            |index: usize,
                             parameter: &Parameter|
                             -> Result<Option<usize>, GeometryError> {
                                let domain = ordered[index].intersection.curve().domain();
                                if parameter.compare(domain.start())?.is_eq() {
                                    Ok(Some(0))
                                } else if parameter.compare(domain.end())?.is_eq() {
                                    Ok(Some(1))
                                } else {
                                    Ok(None)
                                }
                            };
                        let first_end = endpoint(first_index, &first_spatial)?;
                        let second_end = endpoint(second_index, &second_spatial)?;
                        no_interior_contacts[first_index] &= first_end.is_some();
                        no_interior_contacts[second_index] &= second_end.is_some();
                        if let (Some(end), None) = (first_end, second_end) {
                            boundary_junctions[first_index][end] = true;
                        }
                        if let (None, Some(end)) = (first_end, second_end) {
                            boundary_junctions[second_index][end] = true;
                        }
                        if let (Some(first_end), Some(second_end)) = (first_end, second_end) {
                            let uv = ordered[first_index]
                                .intersection
                                .pcurve(operand)
                                .point_at(&first_spatial)?;
                            match self.classify_surface_parameter_on_face(face_id, &uv)? {
                                Classification::Decided(ContourPointLocation::Inside) => {
                                    let a = TraceEnd {
                                        trace: first_index,
                                        side: first_end,
                                    };
                                    let b = TraceEnd {
                                        trace: second_index,
                                        side: second_end,
                                    };
                                    for (here, peer) in [(a, b), (b, a)] {
                                        let neighbors =
                                            &mut endpoint_adjacency[here.trace][here.side];
                                        if !neighbors.contains(&peer) {
                                            push_geometry(neighbors, peer)?;
                                        }
                                    }
                                }
                                // Existing boundary junctions delimit separate
                                // face edits; joining across one can merge
                                // disconnected descendant material regions.
                                Classification::Decided(ContourPointLocation::Boundary) => {
                                    boundary_junctions[first_index][first_end] = true;
                                    boundary_junctions[second_index][second_end] = true;
                                }
                                Classification::Decided(ContourPointLocation::Outside) => {}
                                Classification::Uncertain(reason) => {
                                    return Err(GeometryError::PlanarClassificationUnresolved(
                                        reason,
                                    )
                                    .into());
                                }
                            }
                        }
                        insert_exact_split_parameter(
                            &mut split_parameters[second_index],
                            second_spatial,
                        )?;
                    }
                }
            }
            if ordered.len() >= 2
                && split_parameters
                    .iter()
                    .all(|parameters| parameters.len() == 2)
            {
                let mut bridges = reserved_geometry_buffer(ordered.len())?;
                bridges.extend(
                    ordered
                        .iter()
                        .map(|trace| (trace.source_index, &trace.intersection)),
                );
                if let Some((model, mut partition)) =
                    self.split_face_by_surface_bridge_cycle(face_id, &bridges, operand)?
                {
                    for trace in boundary_traces {
                        push_geometry(&mut partition.traces, trace)?;
                    }
                    return Ok((model, partition));
                }
            }
            // Defer uncrossed chains until individual support traces have
            // partitioned the face. Their interior junctions are retained
            // together rather than required to be pre-existing boundaries.
            let mut uncrossed = reserved_geometry_buffer(ordered.len())?;
            uncrossed
                .extend((0..ordered.len()).filter(|&index| split_parameters[index].len() == 2));
            let loops = closed_trace_chains(
                &ordered,
                &uncrossed,
                &boundary_junctions,
                &endpoint_adjacency,
            )?;
            let mut deferred = reserved_geometry_buffer(ordered.len())?;
            deferred.resize(ordered.len(), false);
            for &index in loops.iter().flatten() {
                deferred[index] = true;
            }
            uncrossed.retain(|&index| !deferred[index] && no_interior_contacts[index]);
            let open_chains =
                open_trace_chains(endpoint_adjacency, &uncrossed, &boundary_junctions)?;
            for &index in open_chains.iter().flatten() {
                deferred[index] = true;
            }

            let mut staged = self.clone();
            let mut faces = geometry_vec([face_id])?;
            // Every original trace has one record, even when several
            // records share one edit or one trace needs several cuts.
            let mut traces = reserved_geometry_buffer(curves.len())?;
            for (index, (trace, parameters)) in ordered.iter().zip(split_parameters).enumerate() {
                if deferred[index] {
                    continue;
                }
                let mut segments = reserved_geometry_buffer(parameters.len() - 1)?;
                for range in parameters.windows(2) {
                    segments.push(trace.intersection.trimmed_interval(&range[0], &range[1])?);
                }
                let mut splits = reserved_geometry_buffer(segments.len())?;
                let mut snapshots = reserved_geometry_buffer(segments.len())?;
                let whole_closed_trace = if segments.len() == 1 {
                    let (start, end) = retained_curve_endpoints(segments[0].curve())?;
                    start.coincides_with(&end)?
                } else {
                    false
                };
                if whole_closed_trace {
                    let segment = &segments[0];
                    let mut candidates = Vec::new();
                    for (index, candidate) in faces.iter().copied().enumerate() {
                        match staged.split_face_by_surface_curve(candidate, segment, operand) {
                            Ok(result) => push_geometry(&mut candidates, (index, result))?,
                            Err(TopologyEditError::ClosedFaceSplitNotInMaterial { .. }) => {}
                            Err(error) => return Err(error),
                        }
                    }
                    let (face_index, (next, split)) = match candidates.as_slice() {
                        [(index, result)] => (*index, result.clone()),
                        [] => {
                            return Err(TopologyEditError::FaceSplitTraceNotInSingleRegion {
                                face: face_id,
                                trace: trace.source_index,
                                segment: 0,
                            });
                        }
                        _ => {
                            return Err(TopologyEditError::FaceSplitTraceAmbiguous {
                                face: face_id,
                                trace: trace.source_index,
                                segment: 0,
                            });
                        }
                    };
                    snapshots.push((staged.clone(), next.clone()));
                    staged = next;
                    faces[face_index] = split.first_face();
                    reserve_geometry_slot(&mut faces)?;
                    faces.insert(face_index + 1, split.second_face());
                    splits.push(split);
                }
                for (segment_index, segment) in segments.iter().enumerate() {
                    if whole_closed_trace {
                        break;
                    }
                    let ends = retained_curve_endpoints(segment.curve())?;
                    let (face_index, candidate) = staged.open_partition_face(
                        face_id,
                        &faces,
                        (trace.source_index, segment_index),
                        std::slice::from_ref(segment),
                        std::slice::from_ref(&ends),
                        operand,
                    )?;
                    let (next, split) =
                        staged.split_face_by_surface_curve(candidate, segment, operand)?;
                    snapshots.push((staged.clone(), next.clone()));
                    staged = next;
                    faces[face_index] = split.first_face();
                    reserve_geometry_slot(&mut faces)?;
                    faces.insert(face_index + 1, split.second_face());
                    splits.push(split);
                }
                let mut curves = reserved_geometry_buffer(segments.len())?;
                curves.extend(segments.into_iter().map(|segment| segment.curve().clone()));
                traces.push(ArenaFaceTracePartition {
                    source_index: trace.source_index,
                    segments: curves,
                    splits,
                    boundary: None,
                    snapshots,
                });
            }
            for chain in open_chains {
                let mut pieces = reserved_geometry_buffer(chain.len())?;
                pieces.extend(
                    chain
                        .iter()
                        .map(|&index| ordered[index].intersection.clone()),
                );
                let (oriented, ends) =
                    staged.orient_surface_curve_chain(face_id, &pieces, operand)?;
                let (face_index, candidate) = staged.open_partition_face(
                    face_id,
                    &faces,
                    (ordered[chain[0]].source_index, 0),
                    &oriented,
                    &ends,
                    operand,
                )?;
                // A prior chain can expose both ends of one remaining
                // segment. Its evidence is a single cut in that revision.
                if let [piece] = pieces.as_slice() {
                    let (next, split) =
                        staged.split_face_by_surface_curve(candidate, piece, operand)?;
                    faces[face_index] = split.first_face();
                    reserve_geometry_slot(&mut faces)?;
                    faces.insert(face_index + 1, split.second_face());
                    traces.push(ArenaFaceTracePartition::single(
                        &ordered[chain[0]],
                        split,
                        staged,
                        next.clone(),
                    )?);
                    staged = next;
                    continue;
                }
                let (next, split) =
                    staged.split_face_by_surface_curve_chain(candidate, &pieces, operand)?;
                let shared_split = Arc::new(split);
                for (chain_index, &index) in chain.iter().enumerate() {
                    let trace = &ordered[index];
                    traces.push(ArenaFaceTracePartition::single(
                        trace,
                        ArenaSurfaceCurveFaceSplit::ChainMember(ArenaChainMemberCurveSplit {
                            chain_index,
                            chain: shared_split.clone(),
                        }),
                        staged.clone(),
                        next.clone(),
                    )?);
                }
                faces[face_index] = shared_split.face.first_face;
                reserve_geometry_slot(&mut faces)?;
                faces.insert(face_index + 1, shared_split.face.second_face);
                staged = next;
            }
            for chain in loops {
                let mut pieces = reserved_geometry_buffer(chain.len())?;
                pieces.extend(
                    chain
                        .iter()
                        .map(|&index| ordered[index].intersection.clone()),
                );
                let mut accepted = Vec::new();
                for candidate in faces.iter().copied() {
                    match staged.split_face_by_surface_curve_loop(candidate, &pieces, operand) {
                        Ok(result) => push_geometry(&mut accepted, result)?,
                        Err(TopologyEditError::ClosedFaceSplitNotInMaterial { .. }) => {}
                        Err(error) => return Err(error),
                    }
                }
                let [(next, split)] = <[_; 1]>::try_from(accepted).map_err(|candidates| {
                    if candidates.is_empty() {
                        TopologyEditError::FaceSplitTraceNotInSingleRegion {
                            face: face_id,
                            trace: ordered[chain[0]].source_index,
                            segment: 0,
                        }
                    } else {
                        TopologyEditError::FaceSplitTraceAmbiguous {
                            face: face_id,
                            trace: ordered[chain[0]].source_index,
                            segment: 0,
                        }
                    }
                })?;
                let split = Arc::new(split);
                for (loop_index, &index) in chain.iter().enumerate() {
                    let trace = &ordered[index];
                    traces.push(ArenaFaceTracePartition::single(
                        trace,
                        ArenaSurfaceCurveFaceSplit::LoopMember(ArenaLoopMemberCurveSplit {
                            loop_index,
                            face: split.clone(),
                        }),
                        staged.clone(),
                        next.clone(),
                    )?);
                }
                push_geometry(&mut faces, split.second_face)?;
                staged = next;
            }
            traces.extend(boundary_traces);
            Ok((
                staged,
                ArenaFacePartition {
                    source_face: face_id,
                    faces,
                    traces,
                },
            ))
        })
    }

    /// Locate a nonempty oriented path among current descendants. Both
    /// endpoints must attach. If several faces share them, use the first
    /// interior junction, or the parameter midpoint of a single segment,
    /// in the selected chart. A boundary witness leaves the choice
    /// ambiguous. Full validation still checks the entire proposed cut.
    fn open_partition_face(
        &self,
        face_id: FaceId,
        faces: &[FaceId],
        (source_index, segment_index): (usize, usize),
        pieces: &[SurfaceIntersectionCurve],
        ends: &[(GeometricPoint3, GeometricPoint3)],
        operand: SurfaceIntersectionOperand,
    ) -> Result<(usize, FaceId), TopologyEditError> {
        let first = &pieces[0];
        let last = &pieces[pieces.len() - 1];
        let mut candidates = Vec::new();
        for (index, candidate) in faces.iter().copied().enumerate() {
            let start_location = self.locate_surface_curve_split_endpoint(
                candidate,
                Endpoint::Start,
                &ends[0].0,
                first,
                operand,
            );
            let end_location = self.locate_surface_curve_split_endpoint(
                candidate,
                Endpoint::End,
                &ends[ends.len() - 1].1,
                last,
                operand,
            );
            if endpoints_attach(start_location, end_location)? {
                push_geometry(&mut candidates, (index, candidate))?;
            }
        }
        if candidates.len() > 1 {
            let curve = first.curve();
            let witness = if pieces.len() == 1 {
                let midpoint = ((curve.domain().represented_start()?
                    + curve.domain().represented_end()?)
                    / Real::from(2))
                .map_err(GeometryError::Numeric)?;
                first.pcurve(operand).point_at(&midpoint.into())?
            } else {
                first.pcurve(operand).point_at(curve.domain().end())?
            };
            let mut interior_candidates = reserved_geometry_buffer(candidates.len())?;
            for (index, candidate) in candidates {
                match self.classify_surface_parameter_on_face(candidate, &witness)? {
                    Classification::Decided(ContourPointLocation::Inside) => {
                        interior_candidates.push((index, candidate));
                    }
                    Classification::Decided(ContourPointLocation::Outside) => {}
                    Classification::Decided(ContourPointLocation::Boundary) => {
                        return Err(TopologyEditError::FaceSplitTraceAmbiguous {
                            face: face_id,
                            trace: source_index,
                            segment: segment_index,
                        });
                    }
                    Classification::Uncertain(reason) => {
                        return Err(GeometryError::PlanarClassificationUnresolved(reason).into());
                    }
                }
            }
            candidates = interior_candidates;
        }
        match candidates.as_slice() {
            [(index, candidate)] => Ok((*index, *candidate)),
            [] => Err(TopologyEditError::FaceSplitTraceNotInSingleRegion {
                face: face_id,
                trace: source_index,
                segment: segment_index,
            }),
            _ => Err(TopologyEditError::FaceSplitTraceAmbiguous {
                face: face_id,
                trace: source_index,
                segment: segment_index,
            }),
        }
    }

    /// Deterministically partitions one planar face by exact line fragments.
    ///
    /// Trace direction and caller order do not affect the resulting topology:
    /// unordered endpoint pairs are sorted by certified lexicographic point
    /// order. Every later trace is subdivided at exact crossings with earlier
    /// traces, then every arranged segment must attach to exactly one current
    /// descendant face. Duplicates, positive-length overlaps, and ambiguous
    /// descendant attachment are typed errors. Traces incident on a hole use
    /// the retained-surface arrangement, including complete bridge cycles
    /// between boundary wires. A proved miss eliminates a descendant,
    /// but cannot hide a resource failure at the opposite endpoint.
    pub fn split_face_by_curves(
        &self,
        face_id: FaceId,
        curves: &[Curve3],
    ) -> Result<(Self, ArenaFacePartition), TopologyEditError> {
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

            let mut traces = Vec::with_capacity(curves.len());
            for (source_index, curve) in curves.iter().enumerate() {
                if curve.kind() != Curve3Kind::Line {
                    return Err(TopologyEditError::UnsupportedFaceSplitCurve(curve.kind()));
                }
                let start = curve.start()?;
                let end = curve.end()?;
                let (lower, upper) =
                    if exact_point_order(&start, &end)? == std::cmp::Ordering::Greater {
                        (end, start)
                    } else {
                        (start, end)
                    };
                let trace = OrderedFaceSplitTrace {
                    source_index,
                    curve: Curve3::line(lower.clone(), upper.clone())?,
                    lower,
                    upper,
                };
                let mut insertion = traces.len();
                while insertion > 0
                    && compare_ordered_face_split_traces(&trace, &traces[insertion - 1])?
                        == std::cmp::Ordering::Less
                {
                    insertion -= 1;
                }
                if insertion > 0
                    && compare_ordered_face_split_traces(&trace, &traces[insertion - 1])?
                        == std::cmp::Ordering::Equal
                {
                    return Err(TopologyEditError::DuplicateFaceSplitTrace {
                        first: traces[insertion - 1].source_index,
                        second: source_index,
                    });
                }
                if insertion < traces.len()
                    && compare_ordered_face_split_traces(&trace, &traces[insertion])?
                        == std::cmp::Ordering::Equal
                {
                    return Err(TopologyEditError::DuplicateFaceSplitTrace {
                        first: traces[insertion].source_index,
                        second: source_index,
                    });
                }
                traces.insert(insertion, trace);
            }

            if traces.len() >= 2 && !face.inner().is_empty() {
                let mut touches_inner = false;
                'traces: for trace in &traces {
                    for (endpoint, point) in [
                        (Endpoint::Start, &trace.lower),
                        (Endpoint::End, &trace.upper),
                    ] {
                        match self.locate_face_boundary_split_endpoint(face_id, endpoint, point) {
                            Ok((wire, _)) if face.inner().contains(&wire) => {
                                touches_inner = true;
                                break 'traces;
                            }
                            Ok(_)
                            | Err(TopologyEditError::FaceSplitEndpointNotOnOuterBoundary {
                                ..
                            }) => {}
                            Err(error) => return Err(error),
                        }
                    }
                }
                if touches_inner {
                    let retained = traces
                        .iter()
                        .map(|trace| {
                            SurfaceIntersectionCurve::on_plane(trace.curve.clone(), surface)
                        })
                        .collect::<Result<Vec<_>, _>>()?;
                    let (model, mut partition) = self.split_face_by_surface_curves(
                        face_id,
                        &retained,
                        SurfaceIntersectionOperand::First,
                    )?;
                    for trace in &mut partition.traces {
                        trace.source_index = traces[trace.source_index].source_index;
                    }
                    return Ok((model, partition));
                }
            }

            let mut staged = self.clone();
            let mut faces = vec![face_id];
            let mut prior_lines = Vec::with_capacity(traces.len());
            let mut partitioned_traces = Vec::with_capacity(traces.len());
            for trace in traces {
                let planar = projected_face_split_line(surface, &trace)?;
                let segments = arranged_face_split_segments(&trace, &planar, &prior_lines)?;
                let mut trace_splits = Vec::with_capacity(segments.len());
                let mut snapshots = Vec::with_capacity(segments.len());
                for (segment_index, segment) in segments.iter().enumerate() {
                    let start = segment.start()?;
                    let end = segment.end()?;
                    let mut candidates = Vec::new();
                    for (index, candidate) in faces.iter().copied().enumerate() {
                        let start_location =
                            staged.locate_face_split_endpoint(candidate, Endpoint::Start, &start);
                        let end_location =
                            staged.locate_face_split_endpoint(candidate, Endpoint::End, &end);
                        if endpoints_attach(start_location, end_location)? {
                            push_geometry(&mut candidates, (index, candidate))?;
                        }
                    }
                    let (face_index, candidate) = match candidates.as_slice() {
                        [(index, candidate)] => (*index, *candidate),
                        [] => {
                            return Err(TopologyEditError::FaceSplitTraceNotInSingleRegion {
                                face: face_id,
                                trace: trace.source_index,
                                segment: segment_index,
                            });
                        }
                        _ => {
                            return Err(TopologyEditError::FaceSplitTraceAmbiguous {
                                face: face_id,
                                trace: trace.source_index,
                                segment: segment_index,
                            });
                        }
                    };
                    let (next, split) = staged.split_face_by_curve(candidate, segment)?;
                    snapshots.push((staged.clone(), next.clone()));
                    staged = next;
                    faces[face_index] = split.face.first_face;
                    faces.insert(face_index + 1, split.face.second_face);
                    trace_splits.push(ArenaSurfaceCurveFaceSplit::Open(split));
                }
                prior_lines.push((trace.source_index, planar));
                partitioned_traces.push(ArenaFaceTracePartition {
                    source_index: trace.source_index,
                    segments,
                    splits: trace_splits,
                    boundary: None,
                    snapshots,
                });
            }
            Ok((
                staged,
                ArenaFacePartition {
                    source_face: face_id,
                    faces,
                    traces: partitioned_traces,
                },
            ))
        })
    }

    /// Recognize a connected cycle crossing the outer wire and one or more holes.
    /// Every crossed wire must meet two bridges at distinct vertices. Return
    /// `None` when the incidence graph does not describe such a cycle. Once
    /// recognized, attachment, chart or validation failures propagate.
    /// An untouched hole contributes one exact chart point for assignment.
    /// Both descendants still require validation after wire compaction.
    /// Refused endpoint, compaction or split record buffers stop publication.
    pub(in crate::topology) fn split_face_by_surface_bridge_cycle(
        &self,
        face_id: FaceId,
        bridges: &[(usize, &SurfaceIntersectionCurve)],
        operand: SurfaceIntersectionOperand,
    ) -> Result<Option<(Self, ArenaFacePartition)>, TopologyEditError> {
        let face = self.face(face_id).expect("surface split prevalidates face");
        let FaceBoundary::Trimmed {
            outer,
            inner: inner_wires,
        } = &face.boundary
        else {
            return Ok(None);
        };
        if inner_wires.is_empty() {
            return Ok(None);
        }

        let mut endpoint_wires = reserved_geometry_buffer(bridges.len())?;
        for (_, bridge) in bridges {
            let (start, end) = retained_curve_endpoints(bridge.curve())?;
            let locate = |endpoint, point| match self
                .locate_surface_curve_boundary_endpoint(face_id, endpoint, point, bridge, operand)
            {
                Ok(location) => Ok(Some(location)),
                Err(TopologyEditError::FaceSplitEndpointNotOnOuterBoundary { .. }) => Ok(None),
                Err(error) => Err(error),
            };
            let Some((start_wire, _)) = locate(Endpoint::Start, &start)? else {
                return Ok(None);
            };
            let Some((end_wire, _)) = locate(Endpoint::End, &end)? else {
                return Ok(None);
            };
            if start_wire == end_wire {
                return Ok(None);
            }
            endpoint_wires.push((start_wire, end_wire));
        }
        let mut wire_incidence = std::collections::HashMap::<WireId, Vec<usize>>::new();
        for (bridge_index, (start_wire, end_wire)) in endpoint_wires.iter().enumerate() {
            wire_incidence
                .entry(*start_wire)
                .or_default()
                .push(bridge_index);
            wire_incidence
                .entry(*end_wire)
                .or_default()
                .push(bridge_index);
        }
        if !wire_incidence.contains_key(outer)
            || wire_incidence
                .values()
                .any(|incidence| incidence.len() != 2)
            || wire_incidence
                .keys()
                .any(|wire| *wire != *outer && !inner_wires.contains(wire))
            || wire_incidence.len() != bridges.len()
        {
            return Ok(None);
        }
        let mut visited_wires = std::collections::HashSet::new();
        visited_wires
            .try_reserve(wire_incidence.len())
            .map_err(|_| GeometryError::Numeric(hyperreal::Problem::Exhausted))?;
        let mut frontier = Vec::new();
        push_geometry(&mut frontier, *outer)?;
        while let Some(wire) = frontier.pop() {
            if !visited_wires.insert(wire) {
                continue;
            }
            for bridge_index in &wire_incidence[&wire] {
                let (start_wire, end_wire) = endpoint_wires[*bridge_index];
                push_geometry(
                    &mut frontier,
                    if start_wire == wire {
                        end_wire
                    } else {
                        start_wire
                    },
                )?;
            }
        }
        if visited_wires.len() != wire_incidence.len() {
            return Ok(None);
        }
        let target_inner = wire_incidence
            .keys()
            .copied()
            .filter(|wire| *wire != *outer)
            .min_by_key(|wire| wire.index())
            .expect("a bridge cycle through the outer wire contains an inner wire");

        /// One trace after both endpoints have been attached, before wire compaction.
        struct AttachedBridge {
            /// Position in the original trace slice.
            source_index: usize,
            /// Spatial curve and both operand charts.
            intersection: SurfaceIntersectionCurve,
            /// Attached start vertex in the staged revision.
            start_vertex: VertexId,
            /// Attached end vertex in the staged revision.
            end_vertex: VertexId,
            /// Subdivision performed if the start lay inside an existing edge.
            start_edge: Option<ArenaEdgeSplit>,
            /// Subdivision performed if the end lay inside an existing edge.
            end_edge: Option<ArenaEdgeSplit>,
            /// Crossed boundary component at the start.
            start_wire: WireId,
            /// Crossed boundary component at the end.
            end_wire: WireId,
        }

        let mut staged = self.clone();
        let mut attached = reserved_geometry_buffer(bridges.len())?;
        for (source_index, bridge) in bridges {
            let (start, end) = retained_curve_endpoints(bridge.curve())?;
            let (next, start_wire, start_vertex, start_edge) = staged
                .attach_surface_curve_boundary_endpoint(
                    face_id,
                    Endpoint::Start,
                    &start,
                    bridge,
                    operand,
                )?;
            staged = next;
            let (next, end_wire, end_vertex, end_edge) = staged
                .attach_surface_curve_boundary_endpoint(
                    face_id,
                    Endpoint::End,
                    &end,
                    bridge,
                    operand,
                )?;
            staged = next;
            attached.push(AttachedBridge {
                source_index: *source_index,
                intersection: (*bridge).clone(),
                start_vertex,
                end_vertex,
                start_edge,
                end_edge,
                start_wire,
                end_wire,
            });
        }

        let mut attached_incidence =
            std::collections::HashMap::<WireId, Vec<(usize, VertexId)>>::new();
        for (bridge_index, bridge) in attached.iter().enumerate() {
            attached_incidence
                .entry(bridge.start_wire)
                .or_default()
                .push((bridge_index, bridge.start_vertex));
            attached_incidence
                .entry(bridge.end_wire)
                .or_default()
                .push((bridge_index, bridge.end_vertex));
        }
        if attached_incidence
            .values()
            .any(|incidence| incidence.len() != 2 || incidence[0].1 == incidence[1].1)
        {
            return Err(TopologyEditError::DegenerateFaceSplit);
        }

        let directed_start = |model: &ArenaModel, edge_use_id: EdgeUseId| {
            let edge_use = model.edge_use(edge_use_id).expect("validated edge use");
            let edge = model.edge(edge_use.edge).expect("validated edge");
            match edge_use.direction {
                Direction::Forward => edge.start,
                Direction::Reversed => edge.end,
            }
        };
        let wire_uses = |model: &ArenaModel, wire: WireId| {
            model
                .wire(wire)
                .expect("validated bridge boundary wire")
                .edge_uses
                .clone()
        };
        let unique_index = |model: &ArenaModel,
                            uses: &[EdgeUseId],
                            vertex: VertexId|
         -> Result<usize, TopologyEditError> {
            let matches = uses
                .iter()
                .enumerate()
                .filter_map(|(index, edge_use)| {
                    (directed_start(model, *edge_use) == vertex).then_some(index)
                })
                .collect::<Vec<_>>();
            match matches.as_slice() {
                [index] => Ok(*index),
                _ => Err(TopologyEditError::VertexNotOnOuterBoundary {
                    face: face_id,
                    vertex,
                }),
            }
        };
        let cyclic_path = |uses: &[EdgeUseId], from: usize, to: usize| {
            let mut path = Vec::new();
            let mut index = from;
            while index != to {
                path.push(uses[index]);
                index = (index + 1) % uses.len();
            }
            path
        };
        let mut boundary_uses = std::collections::HashMap::<WireId, Vec<EdgeUseId>>::new();
        let mut boundary_indices = std::collections::HashMap::<(WireId, usize), usize>::new();
        for (wire, incidence) in &attached_incidence {
            let uses = wire_uses(&staged, *wire);
            for (bridge_index, vertex) in incidence {
                boundary_indices.insert(
                    (*wire, *bridge_index),
                    unique_index(&staged, &uses, *vertex)?,
                );
            }
            boundary_uses.insert(*wire, uses);
        }

        /// Geometry and chart transport used to construct both directed bridge occurrences.
        struct AuthoredBridge {
            /// Spatial carrier of the canonical edge.
            curve: Curve3,
            /// Forward parameter curve in the selected face chart.
            pcurve: Pcurve,
            /// Map from the spatial parameter to the forward pcurve.
            correspondence: ParameterCorrespondence,
            /// Whether the intersection certified this pcurve image on the selected operand.
            image_certificate: bool,
            /// Canonical start of the bridge edge.
            start_vertex: VertexId,
            /// Canonical end of the bridge edge.
            end_vertex: VertexId,
        }
        let authored = attached
            .iter()
            .map(|bridge| {
                let materialized = bridge.intersection.pcurve(operand).materialize()?;
                let correspondence = match materialized.correspondence() {
                    SurfacePcurveCorrespondence::Affine { scale, offset } => {
                        ParameterCorrespondence::affine(scale.clone(), offset.clone())?
                    }
                    SurfacePcurveCorrespondence::AngularSweep { .. } => {
                        return Err(TopologyEditError::UnsupportedFaceSplitCurve(
                            bridge.intersection.curve().kind(),
                        ));
                    }
                };
                Ok(AuthoredBridge {
                    curve: bridge.intersection.curve().clone(),
                    pcurve: Pcurve::new(materialized.curve().clone()),
                    correspondence,
                    image_certificate: bridge.intersection.has_image_certificate(operand),
                    start_vertex: bridge.start_vertex,
                    end_vertex: bridge.end_vertex,
                })
            })
            .collect::<Result<Vec<_>, TopologyEditError>>()?;

        let mut staged = staged;
        let data = Arc::make_mut(&mut staged.data);
        let mut bridge_edges = reserved_geometry_buffer(bridges.len())?;
        let mut bridge_forward_uses = reserved_geometry_buffer(bridges.len())?;
        let mut bridge_reverse_uses = reserved_geometry_buffer(bridges.len())?;
        for bridge in &authored {
            let curve_id = Curve3Id::from_index(data.curves.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Curve3))?;
            data.curves.push(bridge.curve.clone());
            let edge = EdgeId::from_index(data.edges.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Edge))?;
            data.edges.push(Edge {
                start: bridge.start_vertex,
                end: bridge.end_vertex,
                curve: curve_id,
                domain: bridge.curve.domain().clone(),
                endpoint_certificate: true,
            });
            let forward_pcurve = PcurveId::from_index(data.pcurves.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Pcurve))?;
            data.pcurves.push(bridge.pcurve.clone());
            let reverse_pcurve_geometry = bridge.pcurve.reversed()?;
            let reverse_pcurve = PcurveId::from_index(data.pcurves.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Pcurve))?;
            data.pcurves.push(reverse_pcurve_geometry.clone());
            let reverse_correspondence = bridge.correspondence.reversed_pcurve(&bridge.pcurve)?;
            let forward_use = EdgeUseId::from_index(data.edge_uses.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::EdgeUse))?;
            data.edge_uses.push(EdgeUse {
                edge,
                direction: Direction::Forward,
                pcurve: forward_pcurve,
                parameter_correspondence: bridge.correspondence.clone(),
                image_certificate: bridge.image_certificate,
            });
            let reverse_use = EdgeUseId::from_index(data.edge_uses.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::EdgeUse))?;
            data.edge_uses.push(EdgeUse {
                edge,
                direction: Direction::Reversed,
                pcurve: reverse_pcurve,
                parameter_correspondence: reverse_correspondence,
                image_certificate: bridge.image_certificate,
            });
            bridge_edges.push(edge);
            bridge_forward_uses.push(forward_use);
            bridge_reverse_uses.push(reverse_use);
        }

        let bridge_use = |index: usize, from: VertexId, to: VertexId| {
            if authored[index].start_vertex == from && authored[index].end_vertex == to {
                bridge_forward_uses[index]
            } else {
                debug_assert!(
                    authored[index].start_vertex == to && authored[index].end_vertex == from
                );
                bridge_reverse_uses[index]
            }
        };
        let first_bridge = &attached[0];
        let first_from_start = first_bridge.start_wire.index() < first_bridge.end_wire.index();
        let build_path =
            |from_start: bool| -> Result<(Vec<EdgeUseId>, Vec<EdgeUseId>), TopologyEditError> {
                let (start_wire, start_vertex, mut current_wire, first_end_vertex) = if from_start {
                    (
                        first_bridge.start_wire,
                        first_bridge.start_vertex,
                        first_bridge.end_wire,
                        first_bridge.end_vertex,
                    )
                } else {
                    (
                        first_bridge.end_wire,
                        first_bridge.end_vertex,
                        first_bridge.start_wire,
                        first_bridge.start_vertex,
                    )
                };
                let mut path = vec![bridge_use(0, start_vertex, first_end_vertex)];
                let mut bridge_uses = vec![None; attached.len()];
                bridge_uses[0] = Some(path[0]);
                let mut current_bridge = 0;
                let mut visited = std::collections::HashSet::from([0]);
                loop {
                    let incidence = &attached_incidence[&current_wire];
                    let (next_bridge, next_vertex) = incidence
                        .iter()
                        .copied()
                        .find(|(bridge_index, _)| *bridge_index != current_bridge)
                        .expect("validated bridge-cycle degree");
                    let uses = &boundary_uses[&current_wire];
                    path.extend(cyclic_path(
                        uses,
                        boundary_indices[&(current_wire, current_bridge)],
                        boundary_indices[&(current_wire, next_bridge)],
                    ));
                    if next_bridge == 0 {
                        if current_wire != start_wire || next_vertex != start_vertex {
                            return Err(TopologyEditError::DegenerateFaceSplit);
                        }
                        break;
                    }
                    if !visited.insert(next_bridge) {
                        return Err(TopologyEditError::DegenerateFaceSplit);
                    }
                    let bridge = &attached[next_bridge];
                    let (next_wire, opposite_vertex) = if bridge.start_wire == current_wire
                        && bridge.start_vertex == next_vertex
                    {
                        (bridge.end_wire, bridge.end_vertex)
                    } else if bridge.end_wire == current_wire && bridge.end_vertex == next_vertex {
                        (bridge.start_wire, bridge.start_vertex)
                    } else {
                        return Err(TopologyEditError::DegenerateFaceSplit);
                    };
                    let use_id = bridge_use(next_bridge, next_vertex, opposite_vertex);
                    path.push(use_id);
                    bridge_uses[next_bridge] = Some(use_id);
                    current_bridge = next_bridge;
                    current_wire = next_wire;
                }
                if visited.len() != attached.len() {
                    return Err(TopologyEditError::DegenerateFaceSplit);
                }
                Ok((
                    path,
                    bridge_uses
                        .into_iter()
                        .map(|edge_use| edge_use.expect("visited bridge has one use"))
                        .collect(),
                ))
            };
        let (first_path, first_face_bridge_uses) = build_path(first_from_start)?;
        let (second_path, second_face_bridge_uses) = build_path(!first_from_start)?;

        data.wires[outer.index()].edge_uses = first_path;
        // Endpoint attachment and a cycle in the wire-incidence graph do not
        // prove geometric simplicity. A bridge can cross the source boundary
        // or pass through a hole. Revalidate both changed paths and nesting.
        data.wires[outer.index()].simplicity_certificate = false;
        data.wires[target_inner.index()].edge_uses = second_path;
        data.wires[target_inner.index()].simplicity_certificate = false;
        data.faces[face_id.index()] = Face {
            surface: face.surface,
            orientation: face.orientation,
            boundary: FaceBoundary::Trimmed {
                outer: *outer,
                inner: Vec::new(),
            },
        };
        let second_face = FaceId::from_index(data.faces.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Face))?;
        data.faces.push(Face {
            surface: face.surface,
            orientation: face.orientation,
            boundary: FaceBoundary::Trimmed {
                outer: target_inner,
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
        reset_model_caches(data);

        let remaining_inner = inner_wires
            .iter()
            .copied()
            .filter(|wire| !attached_incidence.contains_key(wire));
        let first_region = staged.build_model_wire_curve_path(*outer)?;
        let second_region = staged.build_model_wire_curve_path(target_inner)?;
        let mut first_inner = Vec::new();
        let mut second_inner = Vec::new();
        for wire in remaining_inner {
            let representative = match staged.build_model_wire_contour(wire) {
                Ok(contour) => contour.segments()[0].start().clone().into(),
                Err(GeometryError::UnsupportedPcurveContour) => {
                    staged.build_model_wire_curve_path(wire)?.start()
                }
                Err(error) => return Err(error.into()),
            };
            let classify = |path: &CurvePath2| -> Result<bool, TopologyEditError> {
                match crate::error::classified(path.classify_point(&representative))
                    .map_err(GeometryError::from)?
                {
                    Classification::Decided(ContourPointLocation::Inside) => Ok(true),
                    Classification::Decided(ContourPointLocation::Outside) => Ok(false),
                    Classification::Decided(ContourPointLocation::Boundary) => {
                        Err(BuildError::IntersectingFaceWires {
                            first: *outer,
                            second: wire,
                        }
                        .into())
                    }
                    Classification::Uncertain(reason) => {
                        Err(GeometryError::PlanarClassificationUnresolved(reason).into())
                    }
                }
            };
            match (classify(&first_region)?, classify(&second_region)?) {
                (true, false) => push_geometry(&mut first_inner, wire)?,
                (false, true) => push_geometry(&mut second_inner, wire)?,
                _ => {
                    return Err(BuildError::IntersectingFaceWires {
                        first: *outer,
                        second: wire,
                    }
                    .into());
                }
            }
        }
        let data = Arc::make_mut(&mut staged.data);
        data.faces[face_id.index()].boundary = FaceBoundary::Trimmed {
            outer: *outer,
            inner: first_inner,
        };
        data.faces[second_face.index()].boundary = FaceBoundary::Trimmed {
            outer: target_inner,
            inner: second_inner,
        };
        // Both incidence tables have degree two and the same number of
        // bridges, so this set already has space for every retired wire.
        let mut retired_wires = visited_wires;
        retired_wires.clear();
        retired_wires.extend(
            attached_incidence
                .keys()
                .copied()
                .filter(|wire| *wire != *outer && *wire != target_inner),
        );
        let wire_remap = compact_wire_arena(data, &retired_wires)?;
        let first_wire = wire_remap[outer.index()]
            .expect("the source outer wire survives bridge-cycle compaction");
        let second_wire = wire_remap[target_inner.index()]
            .expect("the selected second wire survives bridge-cycle compaction");
        reset_model_caches(data);
        let staged = staged.revalidate_edited_wires(&[first_wire, second_wire])?;

        let mut edge_uses = reserved_geometry_buffer(bridge_edges.len())?;
        edge_uses.extend(
            first_face_bridge_uses
                .into_iter()
                .zip(second_face_bridge_uses)
                .map(|(first, second)| [first, second]),
        );
        let split = Arc::new(ArenaBoundaryBridgeFaceSplit {
            edges: bridge_edges,
            edge_uses,
            first_wire,
            second_wire,
            wire_remap,
            first_face: face_id,
            second_face,
        });
        let mut traces = reserved_geometry_buffer(attached.len())?;
        for (bridge_index, bridge) in attached.into_iter().enumerate() {
            traces.push(ArenaFaceTracePartition {
                source_index: bridge.source_index,
                segments: geometry_vec([bridge.intersection.curve().clone()])?,
                splits: geometry_vec([ArenaSurfaceCurveFaceSplit::Bridge(
                    ArenaBoundaryBridgeCurveSplit {
                        start_edge: bridge.start_edge,
                        end_edge: bridge.end_edge,
                        bridge_index,
                        face: split.clone(),
                    },
                )])?,
                boundary: None,
                snapshots: geometry_vec([(self.clone(), staged.clone())])?,
            });
        }
        Ok(Some((
            staged,
            ArenaFacePartition {
                source_face: face_id,
                faces: geometry_vec([face_id, second_face])?,
                traces,
            },
        )))
    }
}
