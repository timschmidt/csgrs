//! Full-turn product-domain Booleans and plane cuts of finite revolution faces.
//!
//! For normal plane sections an entire latitude can map to one point.
//! Coplanar sweeps can cover a region several times. Resolve both cases
//! in the finite chart before returning spatial contacts or planar regions.
//!
//! A common exact axis is proved before projecting either profile. The same
//! Hypercurve operation handles native and retained curves; the ordinary solid
//! builder validates every resulting component and cavity.

use super::*;

/// Reduce two certified full turns to a regularized operation in the first
/// solid's radius and height coordinates. An absent certificate or different
/// axis line declines this specialization. A proved empty region succeeds.
/// Rebuild every component and cavity in the first frame, keeping polygonal
/// profiles on the native path. Unresolved comparisons, planar failures and
/// invalid output shells propagate to the caller. Borrow the input
/// certificates and check storage for every mapped or reconstructed
/// polygon and the complete result list before publishing solids.
pub(super) fn coaxial_revolution_boolean(
    first_model: &ArenaModel,
    first_solid: SolidId,
    second_model: &ArenaModel,
    second_solid: SolidId,
    operation: BooleanOp,
) -> Result<Option<ArenaBooleanResult>, BooleanError> {
    let Some(first) = first_model.certified_revolution_profile(first_solid) else {
        return Ok(None);
    };
    let Some(second) = second_model.certified_revolution_profile(second_solid) else {
        return Ok(None);
    };
    let opposite = if vectors_exactly_equal(&first.axis, &second.axis)? {
        false
    } else if vectors_exactly_opposite(&first.axis, &second.axis)? {
        true
    } else {
        return Ok(None);
    };
    let origin_offset = &second.axis_origin - &first.axis_origin;
    let axial_offset = origin_offset.dot(&first.axis);
    let radial_offset = origin_offset - first.axis.clone() * &axial_offset;
    if exact_order(&radial_offset.norm_squared(), &Real::zero())? != Ordering::Equal {
        return Ok(None);
    }
    let (first_region, second_region) = if let (Some(_), Some((second_outer, second_holes))) =
        (first.native_polygons(), second.native_polygons())
    {
        let second_outer = remap_revolution_profile(second_outer, &axial_offset, opposite)?;
        let second_holes = collect_geometry(
            second_holes.map(|hole| remap_revolution_profile(hole, &axial_offset, opposite)),
        )?;
        (
            first.region()?,
            CurveRegion2::try_from_native_contours(geometry_vec([second_outer])?, second_holes)
                .map_err(GeometryError::from)?,
        )
    } else {
        // A full turn has no distinguished meridian ray. Only the axial
        // coordinate changes when origins or unit-axis directions differ.
        let map = hypercurve::Similarity2::try_from_real_affine(
            Real::one(),
            Real::zero(),
            Real::zero(),
            Real::from(if opposite { -1 } else { 1 }),
            Real::zero(),
            axial_offset,
        )
        .map_err(GeometryError::from)?;
        (
            first.region()?,
            second
                .region()?
                .transform_similarity(&map)
                .map_err(GeometryError::from)?,
        )
    };
    let result = first_region
        .boolean_region(&second_region, operation)
        .map_err(GeometryError::from)?;
    if result.is_empty() {
        return Ok(Some(ArenaBooleanResult::Empty));
    }
    let native_polygons = result
        .native_contours_fast_path()
        .map_err(GeometryError::from)?
        .is_some_and(|native| {
            native
                .material_contours()
                .iter()
                .chain(native.hole_contours())
                .all(|contour| {
                    contour
                        .segments()
                        .iter()
                        .all(|segment| matches!(segment, Segment2::Line(_)))
                })
        });
    if !native_polygons {
        let (model, solids) = crate::construction::revolve_curve_region(&result)?;
        let model = orient_revolution_model(model, &first.axis_origin, &first.axis)?;
        return Ok(Some(match solids.as_slice() {
            [] => ArenaBooleanResult::Empty,
            &[solid] => ArenaBooleanResult::Solid { model, solid },
            _ => ArenaBooleanResult::Solids { model, solids },
        }));
    }
    let profiles = match native_contour_profiles(&result)? {
        Classification::Decided(profiles) => profiles,
        Classification::Uncertain(reason) => return Err(BooleanError::Unresolved(reason)),
    };
    let mut solids = reserved_geometry_buffer(profiles.len())?;
    for profile in profiles {
        let outer = line_profile_points(profile.material)?;
        let holes = collect_geometry(profile.holes.into_iter().map(line_profile_points))?;
        solids.push(oriented_revolution_region(
            &outer,
            &holes,
            &first.axis_origin,
            &first.axis,
        )?);
    }
    Ok(Some(if solids.len() == 1 {
        let (model, solid) = solids.pop().expect("one revolution result");
        ArenaBooleanResult::Solid { model, solid }
    } else {
        merge_owned_solids(solids)?
    }))
}

/// Translate polygon heights between coaxial frames. An opposite axis
/// also reflects height, so reverse edge order and direction to preserve
/// winding. Arcs require the general region transformation. Reuse the
/// checked segment array for reversal and propagate invalid joins.
fn remap_revolution_profile(
    profile: &Contour2,
    axial_offset: &Real,
    opposite: bool,
) -> Result<Contour2, BooleanError> {
    let map = |point: &hypercurve::Point2| {
        hypercurve::Point2::new(
            point.x().clone(),
            if opposite {
                axial_offset - point.y()
            } else {
                axial_offset + point.y()
            },
        )
    };
    let mut segments = collect_geometry(profile.segments().iter().map(|segment| {
        match segment {
            Segment2::Line(line) => LineSeg2::try_new(map(line.start()), map(line.end()))
                .map(Segment2::Line)
                .map_err(GeometryError::from)
                .map_err(BooleanError::from),
            Segment2::Arc(_) => Err(BooleanError::UnsupportedOperand),
        }
    }))?;
    if opposite {
        segments.reverse();
        for segment in &mut segments {
            *segment = segment.reversed().map_err(GeometryError::from)?;
        }
    }
    Contour2::try_new(segments)
        .map_err(GeometryError::from)
        .map_err(BooleanError::from)
}

/// Recover one vertex per directed side of a closed polygon. The last
/// side ends at the first vertex. Refuse arcs and propagate vertex
/// storage failure before returning any points.
fn line_profile_points(contour: &Contour2) -> Result<Vec<crate::Point2>, BooleanError> {
    collect_geometry(contour.segments().iter().map(|segment| match segment {
        Segment2::Line(line) => Ok(crate::Point2::new(
            line.start().x().clone(),
            line.start().y().clone(),
        )),
        Segment2::Arc(_) => Err(BooleanError::UnsupportedOperand),
    }))
}

/// Revolve one polygon and its owned cavities about z, then move that
/// solid into the requested frame without changing its arena index.
fn oriented_revolution_region(
    outer: &[crate::Point2],
    holes: &[Vec<crate::Point2>],
    origin: &Point3,
    axis: &crate::Vector3,
) -> Result<(ArenaModel, SolidId), BooleanError> {
    let (model, solid) = crate::construction::revolve_region(outer, holes)?;
    Ok((orient_revolution_model(model, origin, axis)?, solid))
}

/// Place a full turn about a certified unit axis. Any orthonormal pair in
/// its normal plane gives the same solid. Basis or transform errors abort
/// placement of the entire model.
fn orient_revolution_model(
    model: ArenaModel,
    origin: &Point3,
    axis: &crate::Vector3,
) -> Result<ArenaModel, BooleanError> {
    let (x, y) = axis
        .orthonormal_basis_checked()
        .map_err(GeometryError::Numeric)?;
    let transform = Matrix4::from_affine(
        orthonormal_linear(&x, &y, axis),
        [origin.x.clone(), origin.y.clone(), origin.z.clone()],
    );
    Ok(model.transformed(&transform)?)
}

/// The rotation fixes a point on its axis for every angle. A closed
/// connected outer wire attains every profile parameter between its
/// extrema, and holes cannot remove the outer boundary. Ordinary affine
/// meridians and latitudes attain those extrema at vertices. Keep the
/// inverse selections when testing all visits against the closed range.
pub(super) fn axis_in_trim(
    model: &ArenaModel,
    face: FaceId,
    profile: &Curve3,
    contact: &crate::GeometricPoint3,
    point: &Point3,
) -> Result<bool, GeometryError> {
    let Some(outer) = model.face(face).expect("validated face").outer() else {
        return Ok(true);
    };
    let wire = model.wire(outer).expect("validated outer wire");
    let mut range: Option<(Real, Real)> = None;
    for id in wire.edge_uses() {
        let edge_use = model.edge_use(*id).expect("validated edge use");
        let line = model
            .pcurve(edge_use.pcurve())
            .expect("validated pcurve")
            .line_segment()
            .ok_or(GeometryError::UnsupportedPcurveContour)?;
        for v in [line.start().y(), line.end().y()] {
            range = Some(match range {
                None => (v.clone(), v.clone()),
                Some((lo, hi)) => (exact_min(&lo, v)?, exact_max(&hi, v)?),
            });
        }
    }
    let (lo, hi) = range.expect("validated nonempty wire");
    let range = crate::ParameterRange::new(lo.into(), hi.into())?;
    // The carrier can retain just one of several visits. A retained
    // visit proves membership, but a discarded visit cannot disprove it.
    if let Some((source, visit)) = contact.curve_source()
        && profile.shares_parameterization(source)
        && range.contains(visit)?
    {
        return Ok(true);
    }
    profile.parameters_of(point)?.meets_subrange(&range)
}

/// Project a coplanar revolution as the union of its regular sheets.
/// The planar Jacobian changes sign when the radius turns. Projecting
/// only the outer boundary can therefore cancel multiply covered points.
/// Split at every such turn and every chart vertex. Between consecutive
/// levels the validated meridians have constant angular order and pair
/// by parity, including around holes. Missing image proofs give no region.
/// Propagate ordering, projection and Boolean failures. Refused side,
/// cut or sheet storage discards all earlier sheets, including any
/// partial union.
pub(super) fn planar_image(
    model: &ArenaModel,
    id: FaceId,
    plane: &Surface,
) -> Result<Option<CurveRegion2>, GeometryError> {
    let surface = face_surface(model, id);
    let face = model.face(id).expect("validated revolution face");
    let Some(outer) = face.outer() else {
        return Ok(None);
    };
    let mut levels = Vec::new();
    let mut sides = Vec::new();
    for wire in std::iter::once(&outer).chain(face.inner()) {
        for usage in model.wire(*wire).expect("validated wire").edge_uses() {
            let usage = model.edge_use(*usage).expect("validated edge use");
            let Some(line) = model
                .pcurve(usage.pcurve())
                .expect("validated pcurve")
                .line_segment()
            else {
                return Ok(None);
            };
            let (a, b) = (line.start(), line.end());
            let (lo, hi) = match exact_order(a.y(), b.y())? {
                Ordering::Equal => continue,
                Ordering::Less => (a.y(), b.y()),
                Ordering::Greater => (b.y(), a.y()),
            };
            if exact_order(a.x(), b.x())? != Ordering::Equal {
                return Ok(None);
            }
            insert_sorted_parameter(&mut levels, lo.clone())?;
            insert_sorted_parameter(&mut levels, hi.clone())?;
            push_geometry(&mut sides, (a.x(), lo, hi))?;
        }
    }
    let (Some(lo), Some(hi)) = (levels.first(), levels.last()) else {
        return Ok(None);
    };
    let range = crate::ParameterRange::new(lo.clone().into(), hi.clone().into())?;
    let Some(cuts) = surface.planar_revolution_cuts(&range)? else {
        return Ok(None);
    };
    for cut in cuts.parameters {
        insert_sorted_parameter(&mut levels, cut)?;
    }
    let mut result: Option<CurveRegion2> = None;
    for pair in levels.windows(2) {
        let (lo, hi) = (&pair[0], &pair[1]);
        let mut angles = Vec::new();
        for &(angle, start, end) in &sides {
            if exact_order(start, lo)? != Ordering::Greater
                && exact_order(end, hi)? != Ordering::Less
            {
                insert_sorted_parameter(&mut angles, angle.clone())?;
            }
        }
        let (spans, remainder) = angles.as_chunks::<2>();
        if !remainder.is_empty() {
            return Ok(None);
        }
        for span @ [start, end] in spans {
            let orbit;
            let turns: &[Real] = if exact_order(&(end - start), &Real::tau())? == Ordering::Less {
                span
            } else {
                // One orbit covers every angle. Split it into regular half turns.
                orbit = [start.clone(), start + Real::pi(), start + Real::tau()];
                &orbit
            };
            for interval in turns.windows(2) {
                let Some(piece) = planar_sheet(
                    surface,
                    plane,
                    &interval[0],
                    &interval[1],
                    lo,
                    hi,
                    cuts.recovered_turn,
                )?
                else {
                    return Ok(None);
                };
                result = Some(match result {
                    None => piece,
                    Some(previous) => previous.boolean_region(&piece, BooleanOp::Union)?,
                });
            }
        }
    }
    Ok(result)
}

/// A strictly monotone radius distinguishes profile parameters. Less
/// than one turn distinguishes all longitudes except at the axis, where
/// the collapsed latitude contributes no edge. Project the four directed
/// sides into the plane, declining unsupported conic images. Check
/// space for all four spatial edges, then for exactly the surviving
/// projections. A failed reservation cannot certify an empty sheet.
fn planar_sheet(
    surface: &Surface,
    plane: &Surface,
    start: &Real,
    end: &Real,
    lo: &Real,
    hi: &Real,
    recovered_turn: bool,
) -> Result<Option<CurveRegion2>, GeometryError> {
    let origin = plane.plane_origin().expect("plane section");
    let (x, y) = plane.plane_directions().expect("plane section");
    let mut edges = reserved_geometry_buffer(4)?;
    for (v, u, reverse) in [(lo, end, false), (hi, start, true)] {
        match surface.revolution_latitude_curve(v, start.clone(), end.clone()) {
            Ok(arc) => edges.push(if reverse { arc.reversed()? } else { arc }),
            Err(GeometryError::SingularSurfaceParameter) => {}
            Err(error) => return Err(error),
        }
        let meridian = surface.revolution_meridian_curve(u)?.subcurve(lo, hi)?;
        edges.push(if reverse {
            meridian.reversed()?
        } else {
            meridian
        });
    }
    let mut projected = reserved_geometry_buffer(edges.len())?;
    for edge in edges {
        let Some(curve) = crate::geometry::project_curve_to_plane_frame(&edge, origin, x, y)?
        else {
            return Ok(None);
        };
        // For newly recovered turns, coincident meridians can have
        // incompatible speeds. Only the oriented image enters this filled
        // region. Keep the original face chart and its edge uses intact.
        if recovered_turn && let Some(CurveGeometry2::RationalBezier(bezier)) = curve.geometry() {
            match bezier.fit_exact_line_image().map_err(GeometryError::from) {
                Ok(BezierLineImageFitRelation::Fit(fit)) => {
                    projected.push(Curve2::try_from(fit.line().clone())?);
                    continue;
                }
                Err(error) if !error.allows_alternative_proof() => return Err(error),
                _ => {}
            }
        }
        projected.push(curve);
    }
    let path = CurvePath2::try_new(projected)?;
    Ok(Some(
        CurveRegion2::try_from_boundary_paths_with_loop_semantics(
            &[path],
            &[CurveRegionLoopRole::Material],
            &[FillRule::NonZero],
        )?,
    ))
}

/// Refuse both the reflected polygon and the reconstructed vertex list.
/// Height maps to 5 − z, with reversed traversal to preserve winding.
#[test]
fn coaxial_remap_storage_retry() {
    use crate::reservation::with_refused_layout;
    let [a, b, c] = [(1, 0), (4, 0), (1, 2)].map(|(r, z)| hypercurve::Point2::from_values(r, z));
    let contour = Contour2::try_new(
        [(a.clone(), b.clone()), (b, c.clone()), (c, a)]
            .map(|(x, y)| Segment2::Line(LineSeg2::try_new(x, y).unwrap()))
            .to_vec(),
    )
    .unwrap();
    let run = || remap_revolution_profile(&contour, &5.into(), true);
    assert!(matches!(
        with_refused_layout::<Segment2, _>(Some(3), 0, run),
        Err(BooleanError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        )))
    ));
    let mapped = run().unwrap();
    let points = || line_profile_points(&mapped);
    assert!(matches!(
        with_refused_layout::<crate::Point2, _>(Some(3), 0, points),
        Err(BooleanError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        )))
    ));
    assert_eq!(
        points().unwrap(),
        [(1, 5), (1, 3), (4, 5)].map(|(r, z)| crate::Point2::new(r.into(), z.into()))
    );
}
