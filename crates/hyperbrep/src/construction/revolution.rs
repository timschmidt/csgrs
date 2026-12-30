//! Connected periodic shells retain procedural meridians and selected latitudes.

use super::*;
use crate::Parameter;

/// Build all material components in one strict arena. Hypercurve supplies
/// the outer loop and hole ownership, including the native contour view
/// when available. Preflight each loop before building its shell. Empty
/// material yields no solids. Any failure discards the unpublished arena.
pub(crate) fn revolve_curve_region(
    region: &CurveRegion2,
) -> Result<(ArenaModel, Vec<SolidId>), ConstructionError> {
    crate::context::strict(|| {
        let components = region.material_components().map_err(GeometryError::from)?;
        let mut builder = ArenaModelBuilder::new();
        let mut solids = reserved_geometry_buffer(components.len())?;
        for component in components {
            // Hypercurve's component decomposition orders the material boundary
            // first and retains its hole ownership and winding certificates.
            let paths = if let Some(native) = component
                .native_contours_fast_path()
                .map_err(GeometryError::from)?
            {
                let [outer] = native.material_contours() else {
                    return Err(ConstructionError::UnsupportedRevolutionProfile);
                };
                std::iter::once(outer)
                    .chain(native.hole_contours())
                    .map(curve_path_from_contour)
                    .collect::<Result<Vec<_>, _>>()?
            } else {
                component
                    .boundary_loops()
                    .iter()
                    .map(|boundary| {
                        CurvePath2::try_new(
                            boundary.curves().map_err(GeometryError::from)?.to_vec(),
                        )
                        .map_err(GeometryError::from)
                    })
                    .collect::<Result<Vec<_>, _>>()?
            };
            let loops = paths
                .iter()
                .map(normalize_revolution_path)
                .collect::<Result<Vec<_>, _>>()?;
            let Some((outer, holes)) = loops.split_first() else {
                return Err(ConstructionError::UnsupportedRevolutionProfile);
            };
            solids.push(add_normalized_region(&mut builder, outer, holes)?);
        }
        Ok((builder.finish()?, solids))
    })
}

/// Turn counterclockwise, positive-radius paths into one outward shell and
/// one inward shell per cavity. Solid admission verifies their nesting.
/// The caller owns the unfinished builder if a later shell fails.
pub(super) fn add_normalized_region(
    builder: &mut ArenaModelBuilder,
    outer: &CurvePath2,
    holes: &[CurvePath2],
) -> Result<SolidId, ConstructionError> {
    let shell =
        add_normalized_curve_path_revolution_shell(builder, outer, ShellDirection::Outward)?;
    let voids = collect_geometry(holes.iter().map(|hole| {
        add_normalized_curve_path_revolution_shell(builder, hole, ShellDirection::Inward)
    }))?;
    Ok(builder.solid(shell, voids)?)
}

/// Every span contributes four vertex, latitude, meridian and face
/// slots. Check the product before computing any flat grid index.
pub(super) fn quarter_count(spans: usize) -> Result<usize, GeometryError> {
    spans
        .checked_mul(4)
        .ok_or(GeometryError::Numeric(hyperreal::Problem::OutOfRange))
}

/// Embed each supported meridian chart in the xz plane and share its
/// four quarter-turn latitudes and four meridian edges with adjacent
/// faces. Selected source parameters survive as the v coordinates of
/// the face trims. Inward shells reverse both the wire and face senses.
/// A missing scalar chart, invalid correspondence or failed incidence
/// check stops construction before the caller publishes a solid.
pub(super) fn add_retained_revolution_shell(
    builder: &mut ArenaModelBuilder,
    profile: &CurvePath2,
    direction: ShellDirection,
) -> Result<crate::ShellId, ConstructionError> {
    let quarter = (Real::pi() / Real::from(2)).map_err(GeometryError::Numeric)?;
    let angles: [_; 5] = std::array::from_fn(|i| &quarter * Real::from(i as i32));
    let mut surfaces = reserved_geometry_buffer(profile.curves().len())?;
    let mut domains = reserved_geometry_buffer(profile.curves().len())?;
    let slots = quarter_count(profile.curves().len())?;
    let mut vertices = reserved_geometry_buffer(slots)?;
    for source in profile.curves() {
        // Point-ordered chords require the curve owner's complete scalar
        // chart proof before their parameters can become surface coordinates.
        // The chart retains both selected endpoint fields on the exact support.
        let chart = source.scalar_chart().map_err(GeometryError::from)?;
        let meridian = Curve3::planar_image(
            chart.curve().clone(),
            Point3::origin(),
            Vector3::x(),
            Vector3::z(),
        )?;
        let domain = meridian.domain().clone();
        let surface = Surface::revolution(meridian, Point3::origin(), Vector3::z())?;
        for angle in &angles[..4] {
            vertices.push(
                builder.vertex(
                    surface
                        .revolution_meridian_curve(angle)?
                        .point_at(domain.start())?,
                )?,
            );
        }
        domains.push(domain);
        surfaces.push(surface);
    }

    let count = surfaces.len();
    let mut latitudes = reserved_geometry_buffer(slots)?;
    let mut meridians = reserved_geometry_buffer(slots)?;
    for i in 0..count {
        for j in 0..4 {
            let curve = surfaces[i].revolution_rotation_curve(
                domains[i].start(),
                ParameterDomain::new(angles[j].clone(), angles[j + 1].clone())?,
                1,
                Real::zero(),
            )?;
            let range = curve.domain().clone();
            let curve = builder.curve(curve)?;
            latitudes.push(builder.edge(
                vertices[i * 4 + j],
                vertices[i * 4 + (j + 1) % 4],
                curve,
                range,
            )?);
            let curve = builder.curve(surfaces[i].revolution_meridian_curve(&angles[j])?)?;
            meridians.push(builder.edge(
                vertices[i * 4 + j],
                vertices[(i + 1) % count * 4 + j],
                curve,
                domains[i].clone(),
            )?);
        }
    }

    let corner = |u: &Real, v: &Parameter| {
        v.curve_parameter()
            .affine_point(Real::zero(), u.clone(), Real::one(), Real::zero())
            .map_err(GeometryError::from)
    };
    let mut faces = reserved_geometry_buffer(slots)?;
    for (i, surface) in surfaces.into_iter().enumerate() {
        let surface = builder.surface(surface)?;
        for j in 0..4 {
            let points = [
                corner(&angles[j], domains[i].start())?,
                corner(&angles[j + 1], domains[i].start())?,
                corner(&angles[j + 1], domains[i].end())?,
                corner(&angles[j], domains[i].end())?,
            ];
            let mut specs = [
                (
                    latitudes[i * 4 + j],
                    Direction::Forward,
                    hypercurve::Axis2::X,
                    0,
                    1,
                ),
                (
                    meridians[i * 4 + (j + 1) % 4],
                    Direction::Forward,
                    hypercurve::Axis2::Y,
                    1,
                    2,
                ),
                (
                    latitudes[(i + 1) % count * 4 + j],
                    Direction::Reversed,
                    hypercurve::Axis2::X,
                    2,
                    3,
                ),
                (
                    meridians[i * 4 + j],
                    Direction::Reversed,
                    hypercurve::Axis2::Y,
                    3,
                    0,
                ),
            ];
            if matches!(direction, ShellDirection::Inward) {
                specs.reverse();
                for (_, direction, _, start, end) in &mut specs {
                    *direction = direction.reversed();
                    std::mem::swap(start, end);
                }
            }
            let mut uses = reserved_geometry_buffer(4)?;
            for (edge, direction, axis, start, end) in specs {
                let pcurve = builder.pcurve(Pcurve::new(
                    Curve2::try_line(points[start].clone(), points[end].clone())
                        .map_err(GeometryError::from)?,
                ))?;
                uses.push(builder.edge_use(
                    edge,
                    direction,
                    pcurve,
                    ParameterCorrespondence::coordinate(axis, Real::one(), Real::zero())?,
                )?);
            }
            let wire = builder.wire(uses)?;
            faces.push(builder.face(
                surface,
                match direction {
                    ShellDirection::Outward => Orientation::Forward,
                    ShellDirection::Inward => Orientation::Reversed,
                },
                wire,
                Vec::new(),
            )?);
        }
    }
    Ok(builder.shell(faces)?)
}

/// Assemble the native line, arc and spline charts in profile order.
/// Each generating curve travels with its exact domain. The two grids
/// each have four entries per profile span, in increasing angle order.
/// For a cavity reverse each cycle, its affine maps and its face normal.
/// Selected charts with coordinate correspondences use the retained
/// construction instead.
pub(super) fn finish_native_shell(
    builder: &mut ArenaModelBuilder,
    direction: ShellDirection,
    quarter: &Real,
    profiles: Vec<(Curve3, ParameterDomain)>,
    circles: &[EdgeId],
    meridians: &[EdgeId],
) -> Result<crate::ShellId, ConstructionError> {
    let spans = profiles.len();
    let count = quarter_count(spans)?;
    debug_assert_eq!(circles.len(), count);
    debug_assert_eq!(meridians.len(), count);
    let mut faces = reserved_geometry_buffer(count)?;
    for (profile_index, (profile, domain)) in profiles.into_iter().enumerate() {
        let next_profile = (profile_index + 1) % spans;
        let surface = builder.surface(Surface::revolution(
            profile,
            Point3::origin(),
            Vector3::z(),
        )?)?;
        let v_min = domain.start();
        let v_max = domain.end();
        for angle_index in 0..4 {
            let next_angle = (angle_index + 1) % 4;
            let u_min = quarter * Real::from(angle_index as i32);
            let u_max = quarter * Real::from(angle_index as i32 + 1);
            let mut specs = [
                (
                    circles[profile_index * 4 + angle_index],
                    Direction::Forward,
                    CurvePoint2::new(u_min.clone(), v_min.clone()),
                    CurvePoint2::new(u_max.clone(), v_min.clone()),
                    ParameterCorrespondence::affine(&u_max - &u_min, u_min.clone())?,
                ),
                (
                    meridians[profile_index * 4 + next_angle],
                    Direction::Forward,
                    CurvePoint2::new(u_max.clone(), v_min.clone()),
                    CurvePoint2::new(u_max.clone(), v_max.clone()),
                    ParameterCorrespondence::affine(v_max - v_min, v_min.clone())?,
                ),
                (
                    circles[next_profile * 4 + angle_index],
                    Direction::Reversed,
                    CurvePoint2::new(u_max.clone(), v_max.clone()),
                    CurvePoint2::new(u_min.clone(), v_max.clone()),
                    ParameterCorrespondence::affine(&u_min - &u_max, u_max.clone())?,
                ),
                (
                    meridians[profile_index * 4 + angle_index],
                    Direction::Reversed,
                    CurvePoint2::new(u_min.clone(), v_max.clone()),
                    CurvePoint2::new(u_min, v_min.clone()),
                    ParameterCorrespondence::affine(v_min - v_max, v_max.clone())?,
                ),
            ];
            if matches!(direction, ShellDirection::Inward) {
                specs.reverse();
                for (_, use_direction, start, end, correspondence) in &mut specs {
                    *use_direction = use_direction.reversed();
                    std::mem::swap(start, end);
                    let ParameterCorrespondence::Affine { scale, offset, .. } = correspondence
                    else {
                        unreachable!("revolution pcurves use affine correspondence");
                    };
                    *correspondence = ParameterCorrespondence::affine(
                        -scale.clone(),
                        scale.clone() + offset.clone(),
                    )?;
                }
            }
            let mut uses = reserved_geometry_buffer(4)?;
            for (edge, use_direction, start, end, correspondence) in specs {
                let pcurve = builder.pcurve(Pcurve::new(
                    Curve2::try_from(LineSeg2::try_new(start, end).map_err(GeometryError::from)?)
                        .map_err(crate::GeometryError::from)?,
                ))?;
                uses.push(builder.edge_use(edge, use_direction, pcurve, correspondence)?);
            }
            let wire = builder.wire(uses)?;
            faces.push(builder.face(
                surface,
                match direction {
                    ShellDirection::Outward => Orientation::Forward,
                    ShellDirection::Inward => Orientation::Reversed,
                },
                wire,
                Vec::new(),
            )?);
        }
    }
    Ok(builder.shell(faces)?)
}
