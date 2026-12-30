//! Interior probes for containment and regularized face selection.
//! Keep chart and spatial coordinates together until the caller has
//! decided whether to transfer the witness to a coincident surface.

use super::*;

/// Return the first available interior point for a planar containment probe,
/// preserving the failure when the witness search cannot certify one.
pub(super) fn planar_face_interior_witness(
    model: &ArenaModel,
    face: FaceId,
) -> Result<Point3, BooleanError> {
    face_interior_parameter_witnesses(model, face)?
        .into_iter()
        .next()
        .map(|(point, _)| point)
        .ok_or(BooleanError::FaceInteriorWitnessUnavailable { face, reason: None })
}

/// Propose spatial points with their source UV parameters. Use domain representatives
/// for whole surfaces and four longitudes at an interior latitude for spherical caps
/// or bands. For other trims try represented vertex averages and
/// 59 grid positions at denominators 2, 4 and 8, including repeats.
/// Geometrically undecided outer bounds trigger extra boundary probes
/// and a grid over finite chart bounds when available. If all proposals
/// miss, clip a horizontal section through the bounds and test its retained
/// intervals. Stop at eight successes. A work or storage refusal discards
/// earlier witnesses. An unsuccessful search cannot prove emptiness.
pub(super) fn face_interior_parameter_witnesses(
    model: &ArenaModel,
    face: FaceId,
) -> Result<Vec<(Point3, crate::Point2)>, BooleanError> {
    let face_record = model.face(face).expect("validated face");
    let surface = model
        .surface(face_record.surface())
        .expect("validated face surface");
    let Some(outer) = face_record.outer() else {
        let parameter = crate::Point2::new(
            surface_parameter_witness(surface.domain().u())?,
            surface_parameter_witness(surface.domain().v())?,
        );
        return Ok(geometry_vec([(
            surface.evaluate_real(&parameter)?,
            parameter,
        )])?);
    };
    if surface.kind() == crate::SurfaceKind::Sphere
        && let Some((lower, upper)) = model.spherical_latitude_range(face)?
    {
        let latitude = ((lower + upper) / Real::from(2)).map_err(GeometryError::Numeric)?;
        let quarter = (Real::pi() / Real::from(2)).map_err(GeometryError::Numeric)?;
        let mut probes = reserved_geometry_buffer(4)?;
        for index in 0..4 {
            let parameter = crate::Point2::new(&quarter * Real::from(index), latitude.clone());
            probes.push((surface.evaluate_real(&parameter)?, parameter));
        }
        return Ok(probes);
    }
    let outer = model.build_model_wire_curve_path(outer)?;
    // Selected vertices without scalar coordinates decline candidate proposals;
    // the exact inside proof and grid below remain authoritative.
    let mut vertices = Vec::new();
    for curve in outer.curves() {
        if let Some(point) = curve.start().coordinates() {
            push_geometry(&mut vertices, point.clone())?;
        }
    }
    // One mean, at most one local mean per vertex and 1 + 9 + 49
    // grid positions. Additional boundary probes can exceed this.
    let capacity = vertices
        .len()
        .checked_add(60)
        .ok_or(GeometryError::Numeric(hyperreal::Problem::OutOfRange))?;
    let mut candidates = reserved_geometry_buffer(capacity)?;
    let vertex_average = average_planar_points(&vertices)?;
    if let Some(average) = &vertex_average {
        candidates.push(average.clone());
    }
    if vertices.len() >= 3 {
        for index in 0..vertices.len() {
            candidates.push(
                average_planar_points(&[
                    vertices[(index + vertices.len() - 1) % vertices.len()].clone(),
                    vertices[index].clone(),
                    vertices[(index + 1) % vertices.len()].clone(),
                ])?
                .expect("three points are nonempty"),
            );
        }
    }
    let mut last_reason = None;
    let bounds = outer.bounds();
    #[cfg(test)]
    let bounds = crate::error::refusals::Query::Bounds.inject(bounds);
    let grid_bounds = match crate::error::classified(bounds).map_err(GeometryError::from)? {
        Classification::Decided(bounds) => Some((
            bounds.min_x().clone(),
            bounds.max_x().clone(),
            bounds.min_y().clone(),
            bounds.max_y().clone(),
        )),
        Classification::Uncertain(reason) => {
            last_reason = Some(reason);
            append_curved_boundary_witness_candidates(
                model,
                &outer,
                face_record.inner(),
                &vertices,
                &vertex_average,
                &mut candidates,
            )?;
            match (
                finite_surface_parameter_bounds(surface.domain().u()),
                finite_surface_parameter_bounds(surface.domain().v()),
            ) {
                (Some((min_x, max_x)), Some((min_y, max_y))) => Some((min_x, max_x, min_y, max_y)),
                _ => None,
            }
        }
    };
    if let Some((min_x, max_x, min_y, max_y)) = &grid_bounds {
        for denominator_value in [2_u64, 4, 8] {
            let denominator = Real::from(denominator_value);
            for u_index in 1..denominator_value {
                for v_index in 1..denominator_value {
                    let u_fraction =
                        (Real::from(u_index) / &denominator).map_err(GeometryError::Numeric)?;
                    let v_fraction =
                        (Real::from(v_index) / &denominator).map_err(GeometryError::Numeric)?;
                    push_geometry(
                        &mut candidates,
                        hypercurve::Point2::new(
                            min_x + (max_x - min_x) * u_fraction,
                            min_y + (max_y - min_y) * v_fraction,
                        ),
                    )?;
                }
            }
        }
    }
    let mut witnesses = Vec::new();
    let mut consider = |candidate: hypercurve::Point2, witnesses: &mut Vec<_>| {
        match model.classify_surface_parameter_on_face(face, &candidate.clone().into())? {
            Classification::Decided(ContourPointLocation::Inside) => {
                let parameter = crate::Point2::new(candidate.x().clone(), candidate.y().clone());
                push_geometry(witnesses, (surface.evaluate_real(&parameter)?, parameter))?;
            }
            Classification::Decided(
                ContourPointLocation::Outside | ContourPointLocation::Boundary,
            ) => {}
            Classification::Uncertain(reason) => last_reason = Some(reason),
        }
        Ok::<_, GeometryError>(())
    };
    for candidate in candidates {
        consider(candidate, &mut witnesses)?;
        if witnesses.len() == 8 {
            return Ok(witnesses);
        }
    }
    if witnesses.is_empty()
        && let Some((min_x, max_x, min_y, max_y)) = grid_bounds
    {
        // A thin annulus can miss every grid point regardless of the
        // alignment of its seams. Clip in UV and sample the line's source
        // intervals, including intervals with selected endpoints. A closed
        // clip can follow a boundary, so still require strict membership.
        let y = Real::average_pair(&min_y, &max_y);
        let line = LineSeg2::try_new(
            hypercurve::Point2::new(min_x, y.clone()),
            hypercurve::Point2::new(max_x, y),
        )
        .map_err(GeometryError::from)?;
        let region = planar_face_region(model, face)?;
        for fragment in Curve2::try_from(line.clone())
            .map_err(crate::GeometryError::from)?
            .trim_inside_region_with_parameters(&region)
            .map_err(GeometryError::from)?
        {
            let t = fragment
                .parameter_range()
                .and_then(|range| range.interior_scalar())
                .map_err(GeometryError::from)?;
            consider(
                line.point_at(t).map_err(GeometryError::from)?,
                &mut witnesses,
            )?;
            if witnesses.len() == 8 {
                break;
            }
        }
    }
    if witnesses.is_empty() {
        Err(BooleanError::FaceInteriorWitnessUnavailable {
            face,
            reason: last_reason,
        })
    } else {
        Ok(witnesses)
    }
}

/// When outer bounds are blocked, propose averages using vertices, points inside
/// each curve's own domain and outer–hole pairs. Work and storage can grow as the
/// product of the boundary sizes. Missing coordinates and invalid evaluations
/// propagate. Reserve the starts and samples for each wire and check
/// candidate growth. Discard all proposals on failure. Every proposal
/// still requires an interior test.
fn append_curved_boundary_witness_candidates(
    model: &ArenaModel,
    outer: &CurvePath2,
    inner_wires: &[crate::WireId],
    vertices: &[hypercurve::Point2],
    vertex_average: &Option<hypercurve::Point2>,
    candidates: &mut Vec<hypercurve::Point2>,
) -> Result<(), GeometryError> {
    let probe = |curve: &Curve2| {
        let parameter = curve.parameter_domain().interior_scalar()?;
        curve.point_at(&parameter.into())
    };
    let count = vertices
        .len()
        .checked_add(outer.curves().len())
        .ok_or(GeometryError::Numeric(hyperreal::Problem::OutOfRange))?;
    let mut outer_boundary_probes = reserved_geometry_buffer(count)?;
    outer_boundary_probes.extend_from_slice(vertices);
    for curve in outer.curves() {
        let sample = probe(curve)?
            .coordinates()
            .cloned()
            .ok_or(GeometryError::UnsupportedPcurveContour)?;
        outer_boundary_probes.push(sample.clone());
        push_geometry(
            candidates,
            average_planar_points(&[
                curve
                    .start()
                    .coordinates()
                    .cloned()
                    .ok_or(GeometryError::UnsupportedPcurveContour)?,
                sample.clone(),
                curve
                    .end()
                    .coordinates()
                    .cloned()
                    .ok_or(GeometryError::UnsupportedPcurveContour)?,
            ])?
            .expect("three curve points are nonempty"),
        )?;
        if let Some(average) = vertex_average {
            push_geometry(
                candidates,
                average_planar_points(&[sample, average.clone()])?
                    .expect("two curve points are nonempty"),
            )?;
        }
    }
    for inner_wire in inner_wires {
        let inner_wire = model.wire(*inner_wire).expect("validated inner wire");
        let mut inner_curves = reserved_geometry_buffer(inner_wire.edge_uses().len())?;
        for edge_use in inner_wire.edge_uses() {
            let edge_use = model.edge_use(*edge_use).expect("validated edge use");
            inner_curves.push(
                model
                    .pcurve(edge_use.pcurve())
                    .expect("validated pcurve")
                    .curve()
                    .clone(),
            );
        }
        let inner = CurvePath2::try_new(inner_curves).map_err(GeometryError::from)?;
        let count = inner
            .curves()
            .len()
            .checked_mul(2)
            .ok_or(GeometryError::Numeric(hyperreal::Problem::OutOfRange))?;
        let mut inner_boundary_probes = reserved_geometry_buffer(count)?;
        inner_boundary_probes.extend(inner.curves().iter().map(|curve| curve.start().clone()));
        for curve in inner.curves() {
            inner_boundary_probes.push(probe(curve)?);
        }
        for outer_probe in &outer_boundary_probes {
            for inner_probe in &inner_boundary_probes {
                push_geometry(
                    candidates,
                    average_planar_points(&[
                        outer_probe.clone(),
                        inner_probe
                            .coordinates()
                            .cloned()
                            .ok_or(GeometryError::UnsupportedPcurveContour)?,
                    ])?
                    .expect("two boundary probes are nonempty"),
                )?;
            }
        }
    }
    Ok(())
}

/// Choose zero on an unbounded axis, the represented midpoint on a closed interval, a
/// half turn on a periodic axis or one unit past a lower bound. Propagate missing
/// scalar bounds and failed division.
fn surface_parameter_witness(
    domain: &crate::SurfaceParameterDomain,
) -> Result<Real, GeometryError> {
    match domain {
        crate::SurfaceParameterDomain::Unbounded => Ok(Real::zero()),
        crate::SurfaceParameterDomain::Closed(domain) => {
            ((domain.represented_start()? + domain.represented_end()?) / Real::from(2))
                .map_err(GeometryError::Numeric)
        }
        crate::SurfaceParameterDomain::Periodic { start, period } => {
            Ok(start + (period / Real::from(2)).map_err(GeometryError::Numeric)?)
        }
        crate::SurfaceParameterDomain::LowerBounded { start } => Ok(start + Real::one()),
    }
}

/// Return represented closed endpoints or one authored period for fallback witness
/// grids. Unbounded axes and selected endpoints without scalar views give `None`.
fn finite_surface_parameter_bounds(domain: &crate::SurfaceParameterDomain) -> Option<(Real, Real)> {
    match domain {
        crate::SurfaceParameterDomain::Closed(domain) => Some((
            domain.start().try_real()?.clone(),
            domain.end().try_real()?.clone(),
        )),
        crate::SurfaceParameterDomain::Periodic { start, period } => {
            Some((start.clone(), start + period))
        }
        crate::SurfaceParameterDomain::Unbounded
        | crate::SurfaceParameterDomain::LowerBounded { .. } => None,
    }
}

/// Compute a coordinate mean for a candidate in the face chart. An empty list gives
/// `None` and division failures propagate. The mean need not lie in material.
fn average_planar_points(
    points: &[hypercurve::Point2],
) -> Result<Option<hypercurve::Point2>, GeometryError> {
    if points.is_empty() {
        return Ok(None);
    }
    let (x, y) = points
        .iter()
        .fold((Real::zero(), Real::zero()), |(x, y), point| {
            (x + point.x(), y + point.y())
        });
    let count = Real::from(points.len() as u64);
    Ok(Some(hypercurve::Point2::new(
        (x / &count).map_err(GeometryError::Numeric)?,
        (y / count).map_err(GeometryError::Numeric)?,
    )))
}

/// Use the authored knot interval on each wire. The bottom midpoints
/// are (4, 0) and (4, 2), so their mean lies in the lower strip.
/// Also check a narrow frame whose hole covers the full grid.
#[cfg(test)]
#[test]
fn boundary_witnesses_use_each_spline_domain() {
    let square = |a: i32, b: i32, start: i32| {
        let points =
            [(a, a), (b, a), (b, b), (a, b)].map(|(x, y)| hypercurve::Point2::from_values(x, y));
        CurvePath2::try_new(
            (0..4)
                .map(|i| {
                    Curve2::try_nurbs(
                        1,
                        vec![points[i].clone(), points[(i + 1) % 4].clone()],
                        vec![Real::one(); 2],
                        [start, start, start + 4, start + 4]
                            .map(Real::from)
                            .to_vec(),
                    )
                    .unwrap()
                })
                .collect(),
        )
        .unwrap()
    };
    let outer = square(0, 8, 2);
    let inner = square(2, 6, 10);
    let (model, face) = crate::construction::planar_face(
        &outer,
        &[inner],
        Point3::origin(),
        crate::Vector3::x(),
        crate::Vector3::y(),
    )
    .unwrap();
    let run = || {
        let mut candidates = Vec::new();
        append_curved_boundary_witness_candidates(
            &model,
            &outer,
            model.face(face).unwrap().inner(),
            &[],
            &None,
            &mut candidates,
        )?;
        Ok::<_, GeometryError>(candidates)
    };
    use crate::reservation::with_refused_reservation;
    let failure = Err(GeometryError::Numeric(hyperreal::Problem::Exhausted));
    assert_eq!(with_refused_reservation::<Curve2, _>(0, run), failure);
    assert_eq!(
        with_refused_reservation::<hypercurve::CurvePoint2, _>(0, run),
        failure
    );
    for skip in 0..6 {
        assert_eq!(
            with_refused_reservation::<hypercurve::Point2, _>(skip, run),
            failure
        );
    }
    let candidates = run().unwrap();
    assert_eq!(candidates.len(), 36);
    assert!(candidates.contains(&hypercurve::Point2::from_values(4, 0)));
    assert!(candidates.contains(&hypercurve::Point2::from_values(4, 1)));

    let (frame, face) = crate::construction::planar_face(
        &square(0, 32, 2),
        &[square(1, 31, 10)],
        Point3::origin(),
        crate::Vector3::x(),
        crate::Vector3::y(),
    )
    .unwrap();
    let witnesses = face_interior_parameter_witnesses(&frame, face).unwrap();
    assert!(!witnesses.is_empty());
    for (point, uv) in witnesses {
        let between = |a: i32, x: &Real, b: i32| {
            exact_order(&a.into(), x).unwrap() == Ordering::Less
                && exact_order(x, &b.into()).unwrap() == Ordering::Less
        };
        assert!(between(0, &uv.x, 32) && between(0, &uv.y, 32));
        assert!(
            [&uv.x, &uv.y]
                .into_iter()
                .any(|x| between(0, x, 1) || between(31, x, 32))
        );
        assert_eq!(point, Point3::new(uv.x, uv.y, Real::zero()));
    }
}
