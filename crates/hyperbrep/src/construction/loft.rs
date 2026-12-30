//! Build one closed loft from corresponding polygon rings. Keep each
//! seam in the arena once and use its two opposite wall occurrences.
use super::*;
use hyperlattice::Vector2;

/// Lofts two or more exactly corresponding polygon sections.
///
/// Sections use one common x/y chart, strictly increasing `z`, and one
/// vertex-for-vertex correspondence. Every adjacent span is certified
/// independently. Positive homothetic spans retain planar ruled sides.
/// Otherwise both endpoints and the complete interpolation must pass the
/// sufficient exact strictly-convex certificate; each side is then one native
/// bilinear rational Bézier patch. Intermediate section rings are
/// identity-shared seams with C⁰ continuity. No
/// nearest-vertex correspondence, sampling, or tolerance sewing is used.
/// Exact solid volume and classification cover every span; exact area of a
/// general bilinear side remains unsupported.
///
/// For the convex case, each quadratic corner turn must stay strictly
/// positive throughout its span. A negative mixed term is allowed when
/// the minimum is still positive. Even isolated flattening fails the test.
pub fn loft(sections: &[LoftSection]) -> Result<(ArenaModel, SolidId), ConstructionError> {
    build_single_shell(|builder| {
        if sections.len() < 2 {
            return Err(ConstructionError::LoftNeedsAtLeastTwoSections);
        }
        for pair in sections.windows(2) {
            require_increasing(&pair[0].z, &pair[1].z, Axis::Z)?;
        }
        let profiles = collect_geometry(
            sections
                .iter()
                .map(|section| normalize_profile(&section.profile, true)),
        )?;
        let count = profiles[0].len();
        if profiles.iter().any(|profile| profile.len() != count) {
            return Err(ConstructionError::IncompatibleLoftSections);
        }
        let span_scales =
            collect_geometry(profiles.windows(2).map(|pair| {
                match certified_loft_scale(&pair[0], &pair[1]) {
                    Ok(scale) => Ok::<_, ConstructionError>(Some(scale)),
                    Err(ConstructionError::IncompatibleLoftSections) => {
                        certify_convex_loft_correspondence(&pair[0], &pair[1])?;
                        Ok(None)
                    }
                    Err(error) => Err(error),
                }
            }))?;

        let mut vertices = reserved_geometry_buffer(sections.len())?;
        for (section, profile) in sections.iter().zip(&profiles) {
            let mut ring = reserved_geometry_buffer(count)?;
            for point in profile {
                ring.push(builder.vertex(
                    (Point3::new(point.x.clone(), point.y.clone(), section.z.clone())).into(),
                )?);
            }
            vertices.push(ring);
        }

        let mut rings = reserved_geometry_buffer(sections.len())?;
        for (section_index, profile) in profiles.iter().enumerate() {
            let mut ring = reserved_geometry_buffer(count)?;
            for index in 0..count {
                let next = (index + 1) % count;
                let curve = builder.curve(Curve3::line(
                    Point3::new(
                        profile[index].x.clone(),
                        profile[index].y.clone(),
                        sections[section_index].z.clone(),
                    ),
                    Point3::new(
                        profile[next].x.clone(),
                        profile[next].y.clone(),
                        sections[section_index].z.clone(),
                    ),
                )?)?;
                ring.push(builder.edge(
                    vertices[section_index][index],
                    vertices[section_index][next],
                    curve,
                    (ParameterDomain::unit()).into(),
                )?);
            }
            rings.push(ring);
        }

        let mut connectors = reserved_geometry_buffer(sections.len() - 1)?;
        for span in 0..sections.len() - 1 {
            let mut span_connectors = reserved_geometry_buffer(count)?;
            for index in 0..count {
                let curve = builder.curve(Curve3::line(
                    Point3::new(
                        profiles[span][index].x.clone(),
                        profiles[span][index].y.clone(),
                        sections[span].z.clone(),
                    ),
                    Point3::new(
                        profiles[span + 1][index].x.clone(),
                        profiles[span + 1][index].y.clone(),
                        sections[span + 1].z.clone(),
                    ),
                )?)?;
                span_connectors.push(builder.edge(
                    vertices[span][index],
                    vertices[span + 1][index],
                    curve,
                    (ParameterDomain::unit()).into(),
                )?);
            }
            connectors.push(span_connectors);
        }

        let cap_surface = |builder: &mut ArenaModelBuilder, z: &Real| {
            builder.surface(Surface::plane(
                Point3::new(Real::zero(), Real::zero(), z.clone()),
                Vector3::x(),
                Vector3::y(),
            )?)
        };
        let bottom_surface = cap_surface(builder, &sections[0].z)?;
        let top_surface = cap_surface(builder, &sections[sections.len() - 1].z)?;
        let mut bottom_uses = reserved_geometry_buffer(count)?;
        for index in (0..count).rev() {
            let next = (index + 1) % count;
            let pcurve = builder.pcurve(Pcurve::new(
                Curve2::try_from(
                    LineSeg2::try_new(
                        curve_point(&profiles[0][next]),
                        curve_point(&profiles[0][index]),
                    )
                    .map_err(GeometryError::from)?,
                )
                .map_err(crate::GeometryError::from)?,
            ))?;
            bottom_uses.push(builder.edge_use(
                rings[0][index],
                Direction::Reversed,
                pcurve,
                ParameterCorrespondence::affine(-Real::one(), Real::one())?,
            )?);
        }
        let bottom_wire = builder.wire(bottom_uses)?;
        let bottom_face = builder.face(
            bottom_surface,
            Orientation::Reversed,
            bottom_wire,
            Vec::new(),
        )?;
        let mut top_uses = reserved_geometry_buffer(count)?;
        let top = profiles.len() - 1;
        for index in 0..count {
            let next = (index + 1) % count;
            let pcurve = builder.pcurve(Pcurve::new(
                Curve2::try_from(
                    LineSeg2::try_new(
                        curve_point(&profiles[top][index]),
                        curve_point(&profiles[top][next]),
                    )
                    .map_err(GeometryError::from)?,
                )
                .map_err(crate::GeometryError::from)?,
            ))?;
            top_uses.push(builder.edge_use(
                rings[top][index],
                Direction::Forward,
                pcurve,
                ParameterCorrespondence::identity(),
            )?);
        }
        let top_wire = builder.wire(top_uses)?;
        let top_face = builder.face(top_surface, Orientation::Forward, top_wire, Vec::new())?;

        let walls = count
            .checked_mul(sections.len() - 1)
            .ok_or(GeometryError::Numeric(hyperreal::Problem::OutOfRange))?;
        let mut faces = capped_faces(bottom_face, top_face, walls)?;
        for span in 0..sections.len() - 1 {
            for index in 0..count {
                let next = (index + 1) % count;
                let point = |section: usize, vertex: usize| {
                    Point3::new(
                        profiles[section][vertex].x.clone(),
                        profiles[section][vertex].y.clone(),
                        sections[section].z.clone(),
                    )
                };
                let lower_start = point(span, index);
                let lower_end = point(span, next);
                let upper_start = point(span + 1, index);
                let upper_end = point(span + 1, next);
                let (side_surface, parameter_points) = if let Some(scale) = &span_scales[span] {
                    (
                        Surface::plane(
                            lower_start.clone(),
                            &lower_end - &lower_start,
                            &upper_start - &lower_start,
                        )?,
                        [
                            CurvePoint2::new(Real::zero(), Real::zero()),
                            CurvePoint2::new(Real::one(), Real::zero()),
                            CurvePoint2::new(scale.clone(), Real::one()),
                            CurvePoint2::new(Real::zero(), Real::one()),
                        ],
                    )
                } else {
                    (
                        Surface::rational_bezier(
                            geometry_vec([
                                geometry_vec([lower_start, lower_end])?,
                                geometry_vec([upper_start, upper_end])?,
                            ])?,
                            {
                                let row = [Real::one(), Real::one()];
                                geometry_vec([geometry_vec(row.clone())?, geometry_vec(row)?])?
                            },
                        )?,
                        [
                            CurvePoint2::new(Real::zero(), Real::zero()),
                            CurvePoint2::new(Real::one(), Real::zero()),
                            CurvePoint2::new(Real::one(), Real::one()),
                            CurvePoint2::new(Real::zero(), Real::one()),
                        ],
                    )
                };
                let side_surface = builder.surface(side_surface)?;
                let side_specs = [
                    (rings[span][index], Direction::Forward, 0, 1),
                    (connectors[span][next], Direction::Forward, 1, 2),
                    (rings[span + 1][index], Direction::Reversed, 2, 3),
                    (connectors[span][index], Direction::Reversed, 3, 0),
                ];
                let mut uses = reserved_geometry_buffer(4)?;
                for (edge, direction, start, end) in side_specs {
                    let pcurve = builder.pcurve(Pcurve::new(
                        Curve2::try_from(
                            LineSeg2::try_new(
                                parameter_points[start].clone(),
                                parameter_points[end].clone(),
                            )
                            .map_err(GeometryError::from)?,
                        )
                        .map_err(crate::GeometryError::from)?,
                    ))?;
                    uses.push(builder.edge_use(
                        edge,
                        direction,
                        pcurve,
                        match direction {
                            Direction::Forward => ParameterCorrespondence::identity(),
                            Direction::Reversed => {
                                ParameterCorrespondence::affine(-Real::one(), Real::one())?
                            }
                        },
                    )?);
                }
                let wire = builder.wire(uses)?;
                faces.push(builder.face(side_surface, Orientation::Forward, wire, Vec::new())?);
            }
        }
        Ok(faces)
    })
}

/// Recover a positive uniform scale from the first nonzero edge
/// component of a validated polygon. Compare every vertex relative to
/// the first to allow translation. Only incompatible sections permit
/// the caller to try the convex interpolation proof.
fn certified_loft_scale(lower: &[Point2], upper: &[Point2]) -> Result<Real, ConstructionError> {
    if lower.len() != upper.len() {
        return Err(ConstructionError::IncompatibleLoftSections);
    }
    let lower_delta = &lower[1] - &lower[0];
    let upper_delta = &upper[1] - &upper[0];
    let lower_x_is_zero = decided_construction_order(compare_reals(
        &lower_delta.0[0],
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == std::cmp::Ordering::Equal;
    let scale = if lower_x_is_zero {
        (&upper_delta.0[1] / &lower_delta.0[1]).map_err(GeometryError::Numeric)?
    } else {
        (&upper_delta.0[0] / &lower_delta.0[0]).map_err(GeometryError::Numeric)?
    };
    if decided_construction_order(compare_reals(
        &scale,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != std::cmp::Ordering::Greater
    {
        return Err(ConstructionError::IncompatibleLoftSections);
    }
    for index in 0..lower.len() {
        let lower_delta = &lower[index] - &lower[0];
        let upper_delta = &upper[index] - &upper[0];
        for (actual, expected) in [
            (&upper_delta.0[0], &scale * &lower_delta.0[0]),
            (&upper_delta.0[1], &scale * &lower_delta.0[1]),
        ] {
            if decided_construction_order(compare_reals(
                actual,
                &expected,
                crate::STRICT_PREDICATES,
            ))? != std::cmp::Ordering::Equal
            {
                return Err(ConstructionError::IncompatibleLoftSections);
            }
        }
    }
    Ok(scale)
}

/// Require positive turns throughout linear interpolation of two
/// simple counterclockwise polygons. Each turn is a quadratic in
/// height fraction. Strict positivity preserves the initial convex
/// turning number through the span. Unresolved signs propagate.
fn certify_convex_loft_correspondence(
    lower: &[Point2],
    upper: &[Point2],
) -> Result<(), ConstructionError> {
    if lower.len() != upper.len() {
        return Err(ConstructionError::IncompatibleLoftSections);
    }
    let edge =
        |points: &[Point2], index: usize| &points[(index + 1) % points.len()] - &points[index];
    let cross =
        |first: &Vector2, second: &Vector2| &first.0[0] * &second.0[1] - &first.0[1] * &second.0[0];
    for index in 0..lower.len() {
        let next = (index + 1) % lower.len();
        let lower_edge = edge(lower, index);
        let lower_next = edge(lower, next);
        let upper_edge = edge(upper, index);
        let upper_next = edge(upper, next);
        let lower_turn = cross(&lower_edge, &lower_next);
        let upper_turn = cross(&upper_edge, &upper_next);
        let mixed_turn = cross(&lower_edge, &upper_next) + cross(&upper_edge, &lower_next);
        if !crate::geometry::positive_loft_turn(&lower_turn, &mixed_turn, &upper_turn)? {
            return Err(ConstructionError::IncompatibleLoftSections);
        }
    }
    Ok(())
}
