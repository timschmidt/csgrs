//! Arrange planar line cuts and preserve the original trace positions
//! when an endpoint network needs the retained surface planner.

use super::endpoints_attach;
use crate::reservation::{
    geometry_vec, push_geometry, reserve_geometry_slot, reserved_geometry_buffer,
};
use crate::topology::*;

impl ArenaModel {
    /// Deterministically partitions one planar face by exact line fragments.
    ///
    /// Trace direction and caller order do not affect the resulting topology:
    /// unordered endpoint pairs are sorted by certified lexicographic point
    /// order. Later lines split at exact crossings with earlier cuts.
    /// A segment lacking a descendant in a multi-line edit can require
    /// a chain, branch or interior loop. Retry that network from the
    /// original face using the retained chart. Multi-line cuts touching
    /// a hole go directly to that planner for possible bridge cycles.
    /// Duplicates, overlapping cuts and unresolved attachments fail.
    /// A proved miss cannot hide a resource failure at the other end.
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

            let mut traces = reserved_geometry_buffer(curves.len())?;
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
                    return self.partition_line_network(face_id, surface, &traces);
                }
            }
            match self.partition_individual_lines(face_id, surface, &traces) {
                Err(TopologyEditError::FaceSplitTraceNotInSingleRegion { .. })
                    if traces.len() >= 2 =>
                {
                    self.partition_line_network(face_id, surface, &traces)
                }
                result => result,
            }
        })
    }

    /// A line may need another piece to reach the boundary. Retain the
    /// exact plane projection only after proving that both ends lie on
    /// the carrier. Affinity then proves the same for the entire segment.
    /// Supply the original indices even when the sorted order differs.
    fn partition_line_network(
        &self,
        face_id: FaceId,
        surface: &Surface,
        traces: &[OrderedFaceSplitTrace],
    ) -> Result<(Self, ArenaFacePartition), TopologyEditError> {
        let mut retained = reserved_geometry_buffer(traces.len())?;
        let origin = surface.plane_origin().expect("validated planar face");
        let (u, v) = surface.plane_directions().expect("validated planar face");
        let normal = u.cross(v);
        for trace in traces {
            if !crate::geometry::controls_in_plane([&trace.lower, &trace.upper], origin, &normal)? {
                return Err(TopologyEditError::FaceSplitTraceNotInSingleRegion {
                    face: face_id,
                    trace: trace.source_index,
                    segment: 0,
                });
            }
            retained.push(SurfaceIntersectionCurve::on_plane(
                trace.curve.clone(),
                surface,
            )?);
        }
        let mut indexed = traces.iter().map(|trace| trace.source_index).zip(&retained);
        let result = self.split_indexed_surface_curves(
            face_id,
            &mut indexed,
            SurfaceIntersectionOperand::First,
        )?;
        // Complete coverage removes a trace from the surface arrangement.
        // Check the omitted pairs before publishing a planar partition.
        if result.1.traces.iter().any(|trace| trace.boundary.is_some()) {
            check_covered_line_pairs(surface, traces, &result.1)?;
        }
        Ok(result)
    }

    /// Stage ordinary boundary-to-boundary cuts in lexicographic order.
    /// Only a missing descendant can prompt a fresh network edit. Drop
    /// every staged revision before that attempt and propagate all other
    /// errors, including refusal of scratch or history storage.
    fn partition_individual_lines(
        &self,
        face_id: FaceId,
        surface: &Surface,
        traces: &[OrderedFaceSplitTrace],
    ) -> Result<(Self, ArenaFacePartition), TopologyEditError> {
        let mut staged = self.clone();
        let mut faces = geometry_vec([face_id])?;
        let mut prior_lines = reserved_geometry_buffer(traces.len())?;
        let mut partitioned_traces = reserved_geometry_buffer(traces.len())?;
        for trace in traces {
            let planar = projected_face_split_line(surface, trace)?;
            let segments = arranged_face_split_segments(trace, &planar, &prior_lines)?;
            let mut trace_splits = reserved_geometry_buffer(segments.len())?;
            let mut snapshots = reserved_geometry_buffer(segments.len())?;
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
                reserve_geometry_slot(&mut faces)?;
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
    }
}

/// The line API rejects overlap even when one or both inputs already
/// run along the rim. Compare those pairs in canonical order using the
/// same predicate as ordinary crossings. A shared endpoint is permitted.
fn check_covered_line_pairs(
    surface: &Surface,
    traces: &[OrderedFaceSplitTrace],
    partition: &ArenaFacePartition,
) -> Result<(), TopologyEditError> {
    let mut covered = reserved_geometry_buffer(traces.len())?;
    covered.resize(traces.len(), false);
    for trace in &partition.traces {
        covered[trace.source_index] = trace.boundary.is_some();
    }
    let mut prior = reserved_geometry_buffer(traces.len())?;
    for trace in traces {
        let line = projected_face_split_line(surface, trace)?;
        for (index, other) in &prior {
            if covered[trace.source_index] || covered[*index] {
                planar_cut_contact((*index, other), (trace.source_index, &line))?;
            }
        }
        prior.push((trace.source_index, line));
    }
    Ok(())
}

/// Order straight cuts by their canonical lower and then upper
/// endpoints independently of the supplied traversal.
fn compare_ordered_face_split_traces(
    left: &OrderedFaceSplitTrace,
    right: &OrderedFaceSplitTrace,
) -> Result<std::cmp::Ordering, GeometryError> {
    let lower = exact_point_order(&left.lower, &right.lower)?;
    if lower != std::cmp::Ordering::Equal {
        return Ok(lower);
    }
    exact_point_order(&left.upper, &right.upper)
}

/// Project both endpoints of a straight cut on a known plane.
/// Projection alone does not prove incidence. A numeric failure
/// or a degenerate local segment prevents the split.
fn projected_face_split_line(
    surface: &Surface,
    trace: &OrderedFaceSplitTrace,
) -> Result<LineSeg2, TopologyEditError> {
    let project =
        |point| project_point_to_surface_plane(point, surface).map_err(build_error_geometry);
    LineSeg2::try_new(project(&trace.lower)?, project(&trace.upper)?)
        .map_err(GeometryError::from)
        .map_err(TopologyEditError::from)
}

/// Classify one pair of planar cuts. Report a positive-length overlap
/// using the original caller indices. An uncertain relation never
/// certifies disjointness. The returned parameter belongs to the later line.
fn planar_cut_contact(
    (prior_source, prior): (usize, &LineSeg2),
    (source, planar): (usize, &LineSeg2),
) -> Result<Option<Real>, TopologyEditError> {
    match planar.intersect_line(prior).map_err(GeometryError::from)? {
        LineLineIntersection::None => Ok(None),
        LineLineIntersection::Point { a_param, .. } => Ok(Some(a_param)),
        LineLineIntersection::Overlap { .. } => {
            Err(TopologyEditError::OverlappingFaceSplitTraces {
                first: prior_source,
                second: source,
            })
        }
        LineLineIntersection::Uncertain { reason } => {
            Err(GeometryError::PlanarClassificationUnresolved(reason).into())
        }
    }
}

/// Intersect a projected straight cut with each earlier line and
/// subdivide its spatial source at distinct interior crossings. Reject
/// overlap with both source indices and preserve uncertain intersections.
/// Return the pieces in increasing unit parameter order. Reserve one
/// segment per interval and propagate storage failure before publication.
fn arranged_face_split_segments(
    trace: &OrderedFaceSplitTrace,
    planar: &LineSeg2,
    prior_lines: &[(usize, LineSeg2)],
) -> Result<Vec<Curve3>, TopologyEditError> {
    let mut cuts = Vec::new();
    for (prior_source, prior) in prior_lines {
        if let Some(parameter) =
            planar_cut_contact((*prior_source, prior), (trace.source_index, planar))?
        {
            insert_face_split_cut(&mut cuts, parameter)?;
        }
    }
    let count = cuts
        .len()
        .checked_add(1)
        .ok_or(GeometryError::Numeric(hyperreal::Problem::OutOfRange))?;
    let mut segments = reserved_geometry_buffer(count)?;
    let mut start = Real::zero();
    for end in cuts.into_iter().chain(std::iter::once(Real::one())) {
        segments.push(Curve3::line(
            trace.curve.evaluate_real(&start)?,
            trace.curve.evaluate_real(&end)?,
        )?);
        start = end;
    }
    Ok(segments)
}

/// Keep only distinct, strictly interior unit parameters in increasing
/// order. Ignore endpoint hits. A comparison or growth failure leaves
/// the preceding cut list intact.
fn insert_face_split_cut(cuts: &mut Vec<Real>, parameter: Real) -> Result<(), TopologyEditError> {
    if decided_model_order(compare_reals(
        &parameter,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != std::cmp::Ordering::Greater
        || decided_model_order(compare_reals(
            &parameter,
            &Real::one(),
            crate::STRICT_PREDICATES,
        ))? != std::cmp::Ordering::Less
    {
        return Ok(());
    }
    for index in 0..cuts.len() {
        match decided_model_order(compare_reals(
            &parameter,
            &cuts[index],
            crate::STRICT_PREDICATES,
        ))? {
            std::cmp::Ordering::Less => {
                reserve_geometry_slot(cuts)?;
                cuts.insert(index, parameter);
                return Ok(());
            }
            std::cmp::Ordering::Equal => return Ok(()),
            std::cmp::Ordering::Greater => {}
        }
    }
    push_geometry(cuts, parameter)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    //! Ordered insertion of multiple cut parameters on one line.
    use super::*;

    /// Endpoints and existing cuts consume no space. A refused front
    /// insertion leaves the same sorted cuts available for retry.
    #[test]
    fn ordered_line_parameter_retry() {
        let half = (Real::one() / Real::from(2)).unwrap();
        let quarter = (half.clone() / Real::from(2)).unwrap();
        let mut cuts = geometry_vec([half.clone()]).unwrap();
        let err = crate::reservation::with_refused_reservation::<Real, _>(0, || {
            for value in [Real::zero(), half.clone(), Real::one(), quarter.clone()] {
                insert_face_split_cut(&mut cuts, value)?;
            }
            Ok::<_, TopologyEditError>(())
        })
        .unwrap_err();
        assert_eq!(
            err,
            TopologyEditError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        );
        assert_eq!(cuts, std::slice::from_ref(&half));
        insert_face_split_cut(&mut cuts, quarter.clone()).unwrap();
        assert_eq!(cuts, [quarter, half]);
    }
}
