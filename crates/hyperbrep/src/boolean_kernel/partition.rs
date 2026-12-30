//! Collect graph traces on each source face and stage exact partitions.
//! The planar diagnostic can skip unresolved pairs. Selection requires
//! the full pass, including retained charts and explicit trim failures.

use super::*;
use crate::reservation::reserve_geometry_slot;

/// Sparse rows sorted by source face. A face with no cut normally
/// needs no storage, even in an arena with many unselected solids.
/// Append in encounter order. Merging collinear supports can remove an
/// earlier entry and append the union at the end of its row.
/// Lookup takes logarithmic time. Out-of-order insertion moves up to
/// one row per previously encountered face.
type TraceRows<T> = Vec<(FaceId, Vec<T>)>;

/// Find or insert a row without allocating for a lookup. Reserve before
/// moving a suffix so a refused insertion leaves all earlier rows intact.
fn trace_row<T>(rows: &mut TraceRows<T>, face: FaceId) -> Result<&mut Vec<T>, GeometryError> {
    let position = match rows.binary_search_by_key(&face, |row| row.0) {
        Ok(i) => i,
        Err(i) => {
            reserve_geometry_slot(rows)?;
            rows.insert(i, (face, Vec::new()));
            i
        }
    };
    Ok(&mut rows[position].1)
}

/// Split planar faces of the chosen operand using available graph traces and coplanar
/// straight supports from the other solid. Skip nonplanes and point-only or
/// unresolved trims. Reject unavailable coincident cuts and unsupported region
/// transfers. Edits run in face order on a clone. This partial diagnostic pass does
/// not establish readiness for selection.
pub(super) fn partition_graph_planar_faces(
    model: &ArenaModel,
    graph: &ArenaSolidIntersectionGraph,
    first: bool,
) -> Result<(ArenaModel, Vec<ArenaFacePartition>), BooleanError> {
    let mut traces = TraceRows::<Curve3>::new();
    for pair in &graph.intersections {
        let face = if first {
            pair.first_face
        } else {
            pair.second_face
        };
        let Some(face_record) = model.face(face) else {
            return Err(BooleanError::Topology(
                TopologyEditError::InvalidReference {
                    kind: crate::EntityKind::Face,
                    index: face.index(),
                },
            ));
        };
        if model
            .surface(face_record.surface())
            .expect("validated graph face surface")
            .kind()
            != crate::SurfaceKind::Plane
        {
            continue;
        }
        if matches!(
            (&pair.relation, &pair.trim),
            (
                FacePairRelation::Exact(SurfaceSurfaceIntersection::Coincident),
                FacePairTrim::NotAvailable
            )
        ) {
            return Err(BooleanError::CoplanarPartitionUnsupported {
                first_face: pair.first_face,
                second_face: pair.second_face,
            });
        }
        match &pair.trim {
            FacePairTrim::CurveFragments(fragments) => {
                for fragment in planar_line_support_split_traces(model, face, fragments)? {
                    push_unique_planar_trace(trace_row(&mut traces, face)?, fragment)?;
                }
            }
            FacePairTrim::SurfaceCurveFragments(fragments)
            | FacePairTrim::Components {
                surface_curve_fragments: fragments,
                ..
            } => {
                let curves = fragments.iter().map(SurfaceIntersectionCurve::curve);
                for fragment in planar_line_support_split_traces(model, face, curves)? {
                    push_unique_planar_trace(trace_row(&mut traces, face)?, fragment)?;
                }
            }
            FacePairTrim::CoincidentFaces {
                first_traces,
                second_traces,
            } => {
                let fragments = if first { first_traces } else { second_traces };
                for fragment in fragments {
                    push_unique_planar_trace(
                        trace_row(&mut traces, face)?,
                        fragment.curve().clone(),
                    )?;
                }
            }
            FacePairTrim::SurfaceRegion {
                parameterized_on, ..
            } => {
                let operand = if first {
                    SurfaceIntersectionOperand::First
                } else {
                    SurfaceIntersectionOperand::Second
                };
                if operand != *parameterized_on {
                    return Err(BooleanError::FacePartitionUnsupported { face });
                }
                let Some(region_traces) = surface_region_plane_traces(graph, pair)? else {
                    return Err(BooleanError::FacePartitionUnsupported { face });
                };
                for fragment in region_traces {
                    push_unique_planar_trace(trace_row(&mut traces, face)?, fragment)?;
                }
            }
            FacePairTrim::NotAvailable
            | FacePairTrim::CompleteCarrier
            | FacePairTrim::PointContact(_)
            | FacePairTrim::NoContact
            | FacePairTrim::PlanarBoundaryContact { .. }
            | FacePairTrim::NoCurveInterior
            | FacePairTrim::Unresolved(_) => {}
        }
    }
    let (source_solid, opposite_model, opposite_solid) = if first {
        (graph.first_solid, &graph.second_model, graph.second_solid)
    } else {
        (graph.second_solid, &graph.first_model, graph.first_solid)
    };
    add_opposite_planar_edge_supports(
        model,
        source_solid,
        opposite_model,
        opposite_solid,
        &mut traces,
    )?;

    let mut staged = model.clone();
    let mut partitions = reserved_geometry_buffer(traces.len())?;
    for (face, curves) in traces {
        let (next, partition) = staged.split_face_by_curves(face, &curves)?;
        staged = next;
        partitions.push(partition);
    }
    Ok((staged, partitions))
}

/// Partition the chosen operand before classifying material. Collect straight planar
/// cuts and charted traces by face, converting cuts to charted intervals when both
/// occur. Reject unresolved trims, unsupported carriers, missing target charts and
/// failed edits. Isolated points and boundary-only evidence require no split. Return
/// the staged revision and partitions in source face order. Discard
/// staged work on any failed reservation. These checks cover the graph
/// tables, leaving the individual geometric algorithms responsible for
/// their own temporary storage.
pub(super) fn partition_graph_faces(
    model: &ArenaModel,
    graph: &ArenaSolidIntersectionGraph,
    first: bool,
) -> Result<(ArenaModel, Vec<ArenaFacePartition>), BooleanError> {
    let mut planar_traces = TraceRows::<Curve3>::new();
    let mut surface_traces = TraceRows::<SurfaceIntersectionCurve>::new();
    for pair in &graph.intersections {
        let face = if first {
            pair.first_face
        } else {
            pair.second_face
        };
        let face_record = model.face(face).ok_or(BooleanError::Topology(
            TopologyEditError::InvalidReference {
                kind: crate::EntityKind::Face,
                index: face.index(),
            },
        ))?;
        let surface = model
            .surface(face_record.surface())
            .expect("validated graph face surface");
        match &pair.trim {
            FacePairTrim::SurfaceCurveFragments(fragments)
            | FacePairTrim::Components {
                surface_curve_fragments: fragments,
                ..
            } => {
                if surface.kind() == crate::SurfaceKind::Plane
                    && fragments
                        .iter()
                        .all(|fragment| fragment.curve().kind() == crate::Curve3Kind::Line)
                {
                    let curves = fragments.iter().map(SurfaceIntersectionCurve::curve);
                    for fragment in planar_line_support_split_traces(model, face, curves)? {
                        push_unique_planar_trace(trace_row(&mut planar_traces, face)?, fragment)?;
                    }
                } else {
                    let row = trace_row(&mut surface_traces, face)?;
                    for fragment in fragments {
                        push_geometry(row, fragment.clone())?;
                    }
                }
            }
            FacePairTrim::CurveFragments(fragments) => {
                if surface.kind() != crate::SurfaceKind::Plane {
                    return Err(BooleanError::FacePartitionUnsupported { face });
                }
                for fragment in planar_line_support_split_traces(model, face, fragments)? {
                    push_unique_planar_trace(trace_row(&mut planar_traces, face)?, fragment)?;
                }
            }
            FacePairTrim::CoincidentFaces {
                first_traces,
                second_traces,
            } => {
                let fragments = if first { first_traces } else { second_traces };
                for fragment in fragments {
                    if surface.kind() == crate::SurfaceKind::Plane
                        && fragment.curve().kind() == crate::Curve3Kind::Line
                    {
                        push_unique_planar_trace(
                            trace_row(&mut planar_traces, face)?,
                            fragment.curve().clone(),
                        )?;
                    } else {
                        push_geometry(trace_row(&mut surface_traces, face)?, fragment.clone())?;
                    }
                }
            }
            FacePairTrim::Unresolved(reason) => return Err(BooleanError::Unresolved(*reason)),
            FacePairTrim::SurfaceRegion {
                parameterized_on,
                covers_contained_face,
                ..
            } => {
                let operand = if first {
                    SurfaceIntersectionOperand::First
                } else {
                    SurfaceIntersectionOperand::Second
                };
                if operand == *parameterized_on {
                    if surface.kind() != crate::SurfaceKind::Plane {
                        return Err(BooleanError::FacePartitionUnsupported { face });
                    }
                    let Some(region_traces) = surface_region_plane_traces(graph, pair)? else {
                        return Err(BooleanError::FacePartitionUnsupported { face });
                    };
                    for fragment in region_traces {
                        push_unique_planar_trace(trace_row(&mut planar_traces, face)?, fragment)?;
                    }
                } else if !covers_contained_face {
                    let Some(region_traces) = surface_region_contained_traces(graph, pair)? else {
                        return Err(BooleanError::FacePartitionUnsupported { face });
                    };
                    let row = trace_row(&mut surface_traces, face)?;
                    for trace in region_traces {
                        push_geometry(row, trace)?;
                    }
                }
            }
            FacePairTrim::NotAvailable | FacePairTrim::CompleteCarrier => match &pair.relation {
                FacePairRelation::Unsupported => {
                    return Err(BooleanError::FacePartitionUnsupported { face });
                }
                FacePairRelation::Exact(
                    SurfaceSurfaceIntersection::None
                    | SurfaceSurfaceIntersection::Point(_)
                    | SurfaceSurfaceIntersection::Points(_),
                ) => {}
                FacePairRelation::Exact(_) => {
                    return Err(BooleanError::FacePartitionUnsupported { face });
                }
            },
            FacePairTrim::PointContact(_)
            | FacePairTrim::NoContact
            | FacePairTrim::PlanarBoundaryContact { .. }
            | FacePairTrim::NoCurveInterior => {}
        }
    }

    let (source_solid, opposite_model, opposite_solid) = if first {
        (graph.first_solid, &graph.second_model, graph.second_solid)
    } else {
        (graph.second_solid, &graph.first_model, graph.first_solid)
    };
    add_opposite_planar_edge_supports(
        model,
        source_solid,
        opposite_model,
        opposite_solid,
        &mut planar_traces,
    )?;

    let operand = if first {
        SurfaceIntersectionOperand::First
    } else {
        SurfaceIntersectionOperand::Second
    };
    let mut staged = model.clone();
    let mut partitions = Vec::new();
    for (face, curves) in planar_traces {
        let requires_surface_partition = surface_traces
            .binary_search_by_key(&face, |row| row.0)
            .is_ok()
            || curves
                .iter()
                .any(|curve| curve.kind() != crate::Curve3Kind::Line);
        if requires_surface_partition {
            let surface = model
                .surface(model.face(face).expect("validated graph face").surface())
                .expect("validated graph face surface");
            let retained = trace_row(&mut surface_traces, face)?;
            for curve in curves {
                retain_planar_surface_trace_boundary_contacts(
                    model, face, curve, surface, operand, retained,
                )?;
            }
        } else {
            let (next, partition) = staged.split_face_by_curves(face, &curves)?;
            staged = next;
            push_geometry(&mut partitions, partition)?;
        }
    }
    for (face, mut curves) in surface_traces {
        if curves.is_empty() {
            continue;
        }
        if curves
            .iter()
            .any(|curve| !curve.pcurve(operand).is_available())
        {
            return Err(BooleanError::FacePartitionUnsupported { face });
        }
        let surface = staged
            .surface(staged.face(face).expect("validated graph face").surface())
            .expect("validated graph face surface");
        if matches!(
            surface.kind(),
            crate::SurfaceKind::Plane | crate::SurfaceKind::Sphere
        ) {
            curves = coalesce_circle_traces(surface, curves, operand)?;
        } else if surface.kind() == crate::SurfaceKind::Cylinder {
            curves = periodic::axial_support_traces(&staged, face, curves, operand)?;
            curves = periodic::disjoint_iso_traces(curves, operand)?;
        }
        // Several face pairs can trace the same curve on this face (for
        // example a curved edge shared by coincident walls): keep one.
        curves = unique_surface_traces(curves, operand, surface)?;
        let (next, partition) = staged.split_face_by_surface_curves(face, &curves, operand)?;
        staged = next;
        push_geometry(&mut partitions, partition)?;
    }
    // Each face is edited by exactly one pass, so there are no ties.
    partitions.sort_unstable_by_key(|partition| partition.source_face);
    Ok((staged, partitions))
}

/// Drop a repeated trace on the same face when exact spatial data
/// agree or the complete relation of the two chart images is a
/// single closed overlap spanning both whole parameter domains.
/// Equal spatial keys keep the earlier trace. On a chart proof prefer a
/// line, circle or rational Bézier, in that order, over a generated image.
/// Incomplete chart reports cannot prove a duplicate.
/// A refused spatial comparison stops before a chart intersection can
/// replace its diagnostic. Reuse the drained input for the output since
/// each candidate contributes at most one trace.
pub(super) fn unique_surface_traces(
    mut curves: Vec<SurfaceIntersectionCurve>,
    operand: SurfaceIntersectionOperand,
    surface: &Surface,
) -> Result<Vec<SurfaceIntersectionCurve>, BooleanError> {
    // Among proved repeats keep the authored native form (line, circle,
    // rational Bézier) over a generated image, so it stitches to the
    // operand edge it repeats.
    let rank = |curve: &SurfaceIntersectionCurve| match curve.curve().kind() {
        Curve3Kind::Line => 0,
        Curve3Kind::CircleArc => 1,
        Curve3Kind::RationalBezier => 2,
        _ => 3,
    };
    let mut kept: Vec<(SurfaceIntersectionCurve, Curve2)> = reserved_geometry_buffer(curves.len())?;
    'candidates: for curve in curves.drain(..) {
        // Compare a certified tensor iso-curve through its native projection
        // when this face is planar. The existing iso-curve chart law proves
        // the entire spatial image, and the trace proves incidence with this
        // plane. Keep the original trace/pcurve for subsequent face editing.
        let image = if surface.kind() == crate::SurfaceKind::Plane
            && let Some(iso) = curve.curve().tensor_image_as_iso_curve()?
        {
            SurfaceIntersectionCurve::on_plane(iso, surface)?
                .pcurve(SurfaceIntersectionOperand::First)
                .materialize()?
                .curve()
                .clone()
        } else {
            curve.pcurve(operand).materialize()?.curve().clone()
        };
        for (existing, existing_image) in kept.iter_mut() {
            match crate::topology::compare_curve3_exact_data(
                &curve.curve().exact_data(),
                &existing.curve().exact_data(),
            ) {
                Ok(Ordering::Equal) => continue 'candidates,
                Ok(_) | Err(GeometryError::UnsupportedIntersection) => {}
                Err(error) if error.allows_alternative_proof() => {}
                Err(error) => return Err(error.into()),
            }
            let relation = image
                .intersect_curve(existing_image)
                .map_err(GeometryError::from)?;
            if relation.is_complete()
                && relation.contacts().is_empty()
                && let [overlap] = relation.overlaps()
                && overlap.includes_start()
                && overlap.includes_end()
                && covers_whole_domain(overlap.first_range(), &image)?
                && covers_whole_domain(overlap.second_range(), existing_image)?
            {
                if rank(&curve) < rank(existing) {
                    *existing = curve;
                    *existing_image = image;
                }
                continue 'candidates;
            }
        }
        kept.push((curve, image));
    }
    curves.extend(kept.into_iter().map(|(curve, _)| curve));
    Ok(curves)
}

/// Whether an overlap range spans the curve's whole scalar parameter domain;
/// unrepresentable endpoints prove nothing.
fn covers_whole_domain(
    range: &hypercurve::CurveParameterRange2,
    curve: &Curve2,
) -> Result<bool, GeometryError> {
    let domain = curve.parameter_domain();
    let (Some(start), Some(end), Some(lower), Some(upper)) = (
        range.start().scalar(),
        range.end().scalar(),
        domain.start().scalar(),
        domain.end().scalar(),
    ) else {
        return Ok(false);
    };
    let equal = |a: &Real, b: &Real| -> Result<bool, GeometryError> {
        Ok(exact_order(a, b)? == Ordering::Equal)
    };
    Ok(
        (equal(start, lower)? && equal(end, upper)?)
            || (equal(start, upper)? && equal(end, lower)?),
    )
}

/// Prepare a planar support for splitting alongside charted traces. Clip in the
/// selected operand and keep the incident boundary records at each retained interval
/// end. Distinguish missing interval support from an unresolved classification.
fn retain_planar_surface_trace_boundary_contacts(
    model: &ArenaModel,
    face: FaceId,
    curve: Curve3,
    surface: &Surface,
    operand: SurfaceIntersectionOperand,
    retained: &mut Vec<SurfaceIntersectionCurve>,
) -> Result<(), BooleanError> {
    let trace = SurfaceIntersectionCurve::on_plane(curve, surface)?;
    let intervals = match retained_curve_face_intervals(
        model,
        face,
        trace.pcurve(operand),
        trace.curve(),
        None,
    )? {
        Classification::Decided(Some(intervals)) => intervals,
        Classification::Decided(None) => {
            return Err(BooleanError::FacePartitionUnsupported { face });
        }
        Classification::Uncertain(reason) => {
            return Err(GeometryError::PlanarClassificationUnresolved(reason).into());
        }
    };
    for interval in intervals {
        push_geometry(retained, interval.fragment(&trace, [operand])?)?;
    }
    Ok(())
}

/// Identify the containing plane and contained face from the original graph
/// revisions. Request plane cuts from the projected boundary. Return `None` without
/// the containment relation or an admitted transfer and propagate proof failures.
fn surface_region_plane_traces(
    graph: &ArenaSolidIntersectionGraph,
    pair: &ArenaFacePairIntersection,
) -> Result<Option<Vec<Curve3>>, BooleanError> {
    let FacePairRelation::Exact(SurfaceSurfaceIntersection::ContainedSurface(contained)) =
        &pair.relation
    else {
        return Ok(None);
    };
    let (contained_model, contained_face, plane_model, plane_face) = match contained {
        SurfaceIntersectionOperand::First => (
            &graph.first_model,
            pair.first_face,
            &graph.second_model,
            pair.second_face,
        ),
        SurfaceIntersectionOperand::Second => (
            &graph.second_model,
            pair.second_face,
            &graph.first_model,
            pair.first_face,
        ),
    };
    contained_face_boundary_traces_on_plane(
        contained_model,
        contained_face,
        plane_model,
        plane_face,
    )
}

/// Transfer the plane boundary into the chart of the partially covered face in the
/// original operand order. Return `None` when containment or the inverse transfer is
/// unavailable. Propagate geometric and topology errors.
fn surface_region_contained_traces(
    graph: &ArenaSolidIntersectionGraph,
    pair: &ArenaFacePairIntersection,
) -> Result<Option<Vec<SurfaceIntersectionCurve>>, BooleanError> {
    let FacePairRelation::Exact(SurfaceSurfaceIntersection::ContainedSurface(contained)) =
        &pair.relation
    else {
        return Ok(None);
    };
    let (contained_model, contained_face, plane_model, plane_face) = match contained {
        SurfaceIntersectionOperand::First => (
            &graph.first_model,
            pair.first_face,
            &graph.second_model,
            pair.second_face,
        ),
        SurfaceIntersectionOperand::Second => (
            &graph.second_model,
            pair.second_face,
            &graph.first_model,
            pair.first_face,
        ),
    };
    contained_face_boundary_traces_from_plane(
        contained_model,
        contained_face,
        plane_model,
        plane_face,
    )
}

/// Collect opposite edges once and visit them in index order for every source plane.
/// Extend a coplanar segment only if clipping proves an interior crossing. Skip
/// unsupported classifications of this optional probe. Propagate other undecided
/// tests, missing coordinates and construction errors. The supplementary cuts can
/// partition beyond the original segment.
fn add_opposite_planar_edge_supports(
    source_model: &ArenaModel,
    source_solid: SolidId,
    opposite_model: &ArenaModel,
    opposite_solid: SolidId,
    traces: &mut TraceRows<Curve3>,
) -> Result<(), BooleanError> {
    let mut opposite_edges = Vec::new();
    for face_id in solid_faces(opposite_model, opposite_solid)? {
        let face = opposite_model
            .face(face_id)
            .expect("validated opposite face");
        for wire_id in face.outer().into_iter().chain(face.inner().iter().copied()) {
            for edge_use in opposite_model
                .wire(wire_id)
                .expect("validated opposite wire")
                .edge_uses()
            {
                let edge = opposite_model
                    .edge_use(*edge_use)
                    .expect("validated opposite use")
                    .edge();
                if !opposite_edges.contains(&edge) {
                    push_geometry(&mut opposite_edges, edge)?;
                }
            }
        }
    }
    opposite_edges.sort_unstable();

    for face_id in solid_faces(source_model, source_solid)? {
        let face = source_model.face(face_id).expect("validated source face");
        let surface = source_model
            .surface(face.surface())
            .expect("validated source surface");
        if surface.kind() != crate::SurfaceKind::Plane {
            continue;
        }
        let origin = surface
            .plane_origin()
            .expect("planar support collection requires a plane");
        let (u, v) = surface
            .plane_directions()
            .expect("planar support collection requires a plane");
        let normal = u.cross(v);
        for edge_id in &opposite_edges {
            let edge = opposite_model
                .edge(*edge_id)
                .expect("validated opposite edge");
            let curve = opposite_model
                .curve(edge.curve())
                .expect("validated opposite curve");
            if curve.kind() != crate::Curve3Kind::Line {
                continue;
            }
            let start = opposite_model
                .vertex(edge.start())
                .expect("validated opposite vertex")
                .point();
            let end = opposite_model
                .vertex(edge.end())
                .expect("validated opposite vertex")
                .point();
            let plane_value = normal.dot(&crate::Vector3::from(origin.clone()));
            if start.compare_linear_form(&normal, &plane_value)? != Ordering::Equal
                || end.compare_linear_form(&normal, &plane_value)? != Ordering::Equal
            {
                continue;
            }
            let start = start
                .try_coordinates()
                .ok_or(GeometryError::UnrepresentablePoint)?;
            let end = end
                .try_coordinates()
                .ok_or(GeometryError::UnrepresentablePoint)?;
            let relevant = match trim_segment_to_planar_face(source_model, face_id, start, end)? {
                Classification::Decided(fragments) => {
                    let mut crosses_interior = false;
                    for fragment in &fragments {
                        if planar_trace_crosses_face_interior(source_model, face_id, fragment)? {
                            crosses_interior = true;
                            break;
                        }
                    }
                    crosses_interior
                }
                Classification::Uncertain(UncertaintyReason::Unsupported) => false,
                Classification::Uncertain(reason) => {
                    return Err(BooleanError::Unresolved(reason));
                }
            };
            if !relevant {
                continue;
            }
            let support = Curve3::line(start.clone(), end.clone())?;
            for trace in planar_line_support_split_traces(
                source_model,
                face_id,
                std::slice::from_ref(&support),
            )? {
                if planar_trace_crosses_face_interior(source_model, face_id, &trace)? {
                    push_unique_planar_trace(trace_row(traces, face_id)?, trace)?;
                }
            }
        }
    }
    Ok(())
}

/// Test the represented midpoint of an already clipped planar interval. Require
/// strict interior membership and propagate undecided location. The caller supplies a
/// single cell between boundary events.
fn planar_trace_crosses_face_interior(
    model: &ArenaModel,
    face: FaceId,
    trace: &Curve3,
) -> Result<bool, GeometryError> {
    let middle = ((trace.domain().represented_start()? + trace.domain().represented_end()?)
        / Real::from(2))
    .map_err(GeometryError::Numeric)?;
    let point = trace.evaluate_real(&middle)?;
    let surface = face_surface(model, face);
    let parameter = project_to_plane(surface, &point)?;
    match crate::error::classified(
        planar_face_region(model, face)?.classify_point(&parameter.clone().into()),
    )? {
        Classification::Decided(RegionPointLocation::Inside) => Ok(true),
        Classification::Decided(RegionPointLocation::Outside | RegionPointLocation::Boundary) => {
            Ok(false)
        }
        Classification::Uncertain(reason) => {
            Err(GeometryError::PlanarClassificationUnresolved(reason))
        }
    }
}

/// Extend each straight cut to the chart bounds, clip its entire support to the face
/// interior and combine repeated intervals. Pass nonlines through unchanged and
/// preserve unresolved classifications or geometry errors.
pub(super) fn planar_line_support_split_traces<'a>(
    model: &ArenaModel,
    face: FaceId,
    fragments: impl IntoIterator<Item = &'a Curve3>,
) -> Result<Vec<Curve3>, BooleanError> {
    let mut traces = Vec::new();
    for fragment in fragments {
        if fragment.kind() != crate::Curve3Kind::Line {
            push_geometry(&mut traces, fragment.clone())?;
            continue;
        }
        let start = fragment.evaluate_real(fragment.domain().represented_start()?)?;
        let end = fragment.evaluate_real(fragment.domain().represented_end()?)?;
        let direction = &end - &start;
        let span = match spanning_segment_on_planar_face(model, face, &start, &direction)? {
            Classification::Decided(span) => span,
            Classification::Uncertain(reason) => return Err(BooleanError::Unresolved(reason)),
        };
        let Some((span_start, span_end)) = span else {
            continue;
        };
        match trim_segment_to_planar_face(model, face, &span_start, &span_end)? {
            Classification::Decided(fragments) => {
                for fragment in fragments {
                    push_unique_planar_trace(&mut traces, fragment)?;
                }
            }
            Classification::Uncertain(reason) => return Err(BooleanError::Unresolved(reason)),
        }
    }
    Ok(traces)
}

/// Skip certified duplicate parameterized traces. Union collinear closed line
/// intervals that meet, restarting the scan after each extension. Keep strict gaps
/// and other curve families separate. Propagate ordering or construction errors.
/// Discard the staged vector on failure since earlier merges can have removed
/// entries.
pub(super) fn push_unique_planar_trace(
    traces: &mut Vec<Curve3>,
    mut candidate: Curve3,
) -> Result<(), GeometryError> {
    let mut index = 0;
    while index < traces.len() {
        let trace = &traces[index];
        if curve_domains_certify_same_parameterization(
            &candidate,
            candidate.domain(),
            trace,
            trace.domain(),
        )? {
            return Ok(());
        }
        if candidate.kind() == Curve3Kind::Line && trace.kind() == Curve3Kind::Line {
            let start = trace.start()?;
            let direction = trace.end()? - &start;
            let a = candidate.start()? - &start;
            let b = candidate.end()? - &start;
            if exact_order(&direction.cross(&a).norm_squared(), &Real::zero())? == Ordering::Equal
                && exact_order(&direction.cross(&b).norm_squared(), &Real::zero())?
                    == Ordering::Equal
            {
                let norm = direction.norm_squared();
                let a = (a.dot(&direction) / &norm).map_err(GeometryError::Numeric)?;
                let b = (b.dot(&direction) / norm).map_err(GeometryError::Numeric)?;
                let lower = exact_min(&a, &b)?;
                let upper = exact_max(&a, &b)?;
                if exact_order(&lower, &Real::one())? != Ordering::Greater
                    && exact_order(&upper, &Real::zero())? != Ordering::Less
                {
                    if exact_order(&lower, &Real::zero())? != Ordering::Less
                        && exact_order(&upper, &Real::one())? != Ordering::Greater
                    {
                        return Ok(());
                    }
                    // The complete collinear intervals overlap or meet. Their
                    // union is one split trace; the graph retains both source
                    // incidences. Strict separation, however tiny, is a gap.
                    candidate = Curve3::line(
                        start.clone() + direction.clone() * exact_min(&lower, &Real::zero())?,
                        start + direction * exact_max(&upper, &Real::one())?,
                    )?;
                    traces.remove(index);
                    index = 0;
                    continue;
                }
            }
        }
        index += 1;
    }
    push_geometry(traces, candidate)
}

#[cfg(test)]
mod tests {
    //! Insertion into a sparse trace table when the second operand
    //! supplies faces in a different order from the first.
    use super::*;

    /// Reuse a full row table without allocating for an existing face.
    /// A refused insertion must leave all entries and their traces in
    /// place. Retry between the same neighbors.
    #[test]
    fn graph_trace_row_retry() {
        let id = |n| FaceId::from_index(n).unwrap();
        let mut rows =
            crate::reservation::geometry_vec([(id(2), vec![7u8]), (id(8), vec![9])]).unwrap();
        let outcome =
            crate::reservation::with_refused_reservation::<(FaceId, Vec<u8>), _>(0, || {
                assert_eq!(trace_row(&mut rows, id(8))?, &[9]);
                trace_row(&mut rows, id(4)).map(|_| ())
            });
        assert_eq!(
            outcome,
            Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        );
        assert_eq!(rows, [(id(2), vec![7]), (id(8), vec![9])]);
        trace_row(&mut rows, id(4)).unwrap().push(3);
        assert_eq!(rows, [(id(2), vec![7]), (id(4), vec![3]), (id(8), vec![9])]);
    }
}
