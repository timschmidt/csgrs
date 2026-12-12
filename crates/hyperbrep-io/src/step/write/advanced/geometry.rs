//! Exact scalar, direction and surface encodings for selected advanced faces and edges.

use super::super::{WriteError, WriteErrorKind, error::Site, number, output::Output};
use super::WrittenSurfaceParameters;
use hyperbrep::{
    Curve3Kind, GeometryError, Point2, Point3, Real, Surface, SurfaceKind, Vector2, Vector3,
};
use hyperlimit::{PredicateOutcome, compare_reals};
use std::cmp::Ordering;

/// Chart, direction and reconstruction witnesses for the encoders below.
#[cfg(test)]
#[path = "geometry_tests.rs"]
mod tests;

/// Compare with strict native predicates and retain the requested refinement and stage on refusal.
pub(super) fn order(a: &Real, b: &Real, site: Site) -> Result<Ordering, WriteError> {
    match compare_reals(a, b, hyperbrep::STRICT_PREDICATES) {
        PredicateOutcome::Decided { value, .. } => Ok(value),
        PredicateOutcome::Unknown { needed, stage } => Err(site.error(WriteErrorKind::Geometry(
            GeometryError::PredicateUnresolved { needed, stage },
        ))),
    }
}

/// Preserve a directly retained ratio or ask the scalar layer for an exact rational normal
/// form. A declined recognition returns `NonRational`. The width limit applies to the ratio
/// obtained here and does not bound the recognition work.
pub(super) fn rational(value: &Real, out: &Output) -> Result<Real, WriteError> {
    let value = if value.exact_rational_ref().is_some() {
        value.clone()
    } else {
        Real::new(
            value
                .exact_rational_normal_form()
                .ok_or_else(|| out.site.error(WriteErrorKind::NonRational))?,
        )
    };
    number::exact(&value, &out.limits, out.site)?;
    Ok(value)
}

/// Admit the native length, divide by metres per output unit and admit the converted ratio.
pub(super) fn length(value: &Real, scale: &Real, out: &Output) -> Result<Real, WriteError> {
    let value = rational(value, out)?;
    let value =
        (&value / scale).map_err(|problem| out.site.error(WriteErrorKind::Numeric(problem)))?;
    rational(&value, out)
}

/// Convert all three native Cartesian lengths to rational coordinates in the selected unit.
pub(super) fn converted(point: &Point3, scale: &Real, out: &Output) -> Result<Point3, WriteError> {
    Ok(Point3::new(
        length(&point.x, scale, out)?,
        length(&point.y, scale, out)?,
        length(&point.z, scale, out)?,
    ))
}

/// Emits already converted coordinates.
pub(super) fn point(out: &mut Output, point: &Point3) -> Result<u64, WriteError> {
    out.entity("CARTESIAN_POINT", |out| {
        out.put("'',(")?;
        out.number(&point.x)?;
        out.put(",")?;
        out.number(&point.y)?;
        out.put(",")?;
        out.number(&point.z)?;
        out.put(")")
    })
}

/// Admit directly retained component widths, then find primitive integer direction ratios.
/// When components lack a direct rational view, divide by the absolute first strictly
/// nonzero component. This can cancel a common irrational factor while preserving orientation.
/// Reject an undecided pivot, unrecognized rational ratio, zero vector or exceeded allowance.
pub(super) fn direction_values(vector: &Vector3, out: &Output) -> Result<Vector3, WriteError> {
    // Check every directly retained rational component before any projective
    // division. Normalized rational directions may share an irrational factor.
    for i in 0..3 {
        if vector[i].exact_rational_ref().is_some() {
            number::exact(&vector[i], &out.limits, out.site)?;
        }
    }
    let ratios = match number::primitive_direction(vector, &out.limits, out.site) {
        Ok(value) => value,
        Err(WriteError {
            kind: WriteErrorKind::NonRational,
            ..
        }) => {
            let mut pivot = None;
            for i in 0..3 {
                if order(&vector[i], &Real::zero(), out.site)? != Ordering::Equal {
                    pivot = Some(vector[i].abs());
                    break;
                }
            }
            let pivot =
                pivot.ok_or_else(|| out.site.error(WriteErrorKind::Invalid("zero direction")))?;
            let mut ratios = [Real::zero(), Real::zero(), Real::zero()];
            for i in 0..3 {
                ratios[i] = rational(
                    &(&vector[i] / &pivot)
                        .map_err(|problem| out.site.error(WriteErrorKind::Numeric(problem)))?,
                    out,
                )?;
            }
            number::primitive_direction(&Vector3::new(ratios), &out.limits, out.site)?
        }
        Err(error) => return Err(error),
    };
    Ok(ratios)
}

/// Emit an oriented DIRECTION using the admitted primitive integer ratios.
pub(super) fn direction(out: &mut Output, vector: &Vector3) -> Result<u64, WriteError> {
    let ratios = direction_values(vector, out)?;
    out.entity("DIRECTION", |out| {
        out.put("'',(")?;
        out.number(&ratios[0])?;
        out.put(",")?;
        out.number(&ratios[1])?;
        out.put(",")?;
        out.number(&ratios[2])?;
        out.put(")")
    })
}

/// Emit a scaled origin and two directions, then reference them from an AXIS2_PLACEMENT_3D.
pub(super) fn placement(
    out: &mut Output,
    origin: &Point3,
    axis: &Vector3,
    x: &Vector3,
    scale: &Real,
) -> Result<u64, WriteError> {
    let origin = converted(origin, scale, out)?;
    let origin = point(out, &origin)?;
    let axis = direction(out, axis)?;
    let x = direction(out, x)?;
    out.entity("AXIS2_PLACEMENT_3D", |out| {
        out.put("'',")?;
        out.reference(origin)?;
        out.put(",")?;
        out.reference(axis)?;
        out.put(",")?;
        out.reference(x)
    })
}

/// Project native chart vectors onto the orthonormal STEP plane axes in output units.
/// The cross product of the source chart vectors fixes the orientation.
fn plane(
    out: &mut Output,
    origin: &Point3,
    u: &Vector3,
    v: &Vector3,
    scale: &Real,
) -> Result<(u64, WrittenSurfaceParameters, bool), WriteError> {
    let divide = |value: Real| {
        (value / scale).map_err(|problem| out.site.error(WriteErrorKind::Numeric(problem)))
    };
    let normal = u.cross(v);
    let x = u
        .normalize_checked()
        .map_err(|problem| out.site.error(WriteErrorKind::Numeric(problem)))?;
    let axis = normal
        .normalize_checked()
        .map_err(|problem| out.site.error(WriteErrorKind::Numeric(problem)))?;
    let y = axis
        .cross(&x)
        .normalize_checked()
        .map_err(|problem| out.site.error(WriteErrorKind::Numeric(problem)))?;
    let parameters = WrittenSurfaceParameters {
        origin: Point2::origin(),
        u: Vector2::new([divide(u.dot(&x))?, divide(u.dot(&y))?]),
        v: Vector2::new([divide(v.dot(&x))?, divide(v.dot(&y))?]),
    };
    let placement = placement(out, origin, &normal, u, scale)?;
    let id = out.entity("PLANE", |out| {
        out.put("'',")?;
        out.reference(placement)
    })?;
    Ok((id, parameters, false))
}

/// Emit a placed cylindrical support with its radius converted to the selected length unit.
fn cylinder(
    out: &mut Output,
    origin: &Point3,
    axis: &Vector3,
    x: &Vector3,
    radius: &Real,
    scale: &Real,
) -> Result<u64, WriteError> {
    let radius = length(radius, scale, out)?;
    let placement = placement(out, origin, axis, x, scale)?;
    out.entity("CYLINDRICAL_SURFACE", |out| {
        out.put("'',")?;
        out.reference(placement)?;
        out.put(",")?;
        out.number(&radius)
    })
}

/// Emit a plane, cylinder, torus or supported line, circle or spline extrusion and its
/// native-to-STEP parameter map. The Boolean records an orientation reversal. Cones use
/// a face-dependent encoder in the caller. Oblique circular sweeps cannot use this cylinder map.
pub(super) fn surface(
    out: &mut Output,
    source: &Surface,
    scale: &Real,
) -> Result<(u64, WrittenSurfaceParameters, bool), WriteError> {
    let divide = |value: Real| {
        (value / scale).map_err(|problem| out.site.error(WriteErrorKind::Numeric(problem)))
    };
    match source.kind() {
        SurfaceKind::Plane => {
            let origin = source.plane_origin().expect("plane origin");
            let (u, v) = source.plane_directions().expect("plane directions");
            plane(out, origin, u, v, scale)
        }
        SurfaceKind::Cylinder => {
            let data = source.cylindrical_geometry().expect("cylinder data");
            let parameters = WrittenSurfaceParameters {
                origin: Point2::origin(),
                u: Vector2::new([Real::one(), Real::zero()]),
                v: Vector2::new([Real::zero(), divide(Real::one())?]),
            };
            let id = cylinder(out, data.origin, data.axis, data.x, data.radius, scale)?;
            Ok((id, parameters, false))
        }
        SurfaceKind::Torus => {
            let data = source.toroidal_geometry().expect("torus data");
            let major = length(data.major_radius, scale, out)?;
            let minor = length(data.minor_radius, scale, out)?;
            let placement = placement(out, data.center, data.axis, data.x, scale)?;
            let id = out.entity("TOROIDAL_SURFACE", |out| {
                out.put("'',")?;
                out.reference(placement)?;
                out.put(",")?;
                out.number(&major)?;
                out.put(",")?;
                out.number(&minor)
            })?;
            Ok((
                id,
                WrittenSurfaceParameters {
                    origin: Point2::origin(),
                    u: Vector2::new([Real::one(), Real::zero()]),
                    v: Vector2::new([Real::zero(), Real::one()]),
                },
                false,
            ))
        }
        SurfaceKind::Extrusion => {
            let (profile, direction) = source
                .extrusion_profile_and_direction()
                .expect("extrusion data");
            if matches!(
                profile.kind(),
                Curve3Kind::RationalBezier | Curve3Kind::Nurbs
            ) {
                let curve = super::spline::curve(out, profile, scale)?;
                let magnitude = length(&direction.norm(), scale, out)?;
                let direction = self::direction(out, direction)?;
                let vector = out.entity("VECTOR", |out| {
                    out.put("'',")?;
                    out.reference(direction)?;
                    out.put(",")?;
                    out.number(&magnitude)
                })?;
                let surface = out.entity("SURFACE_OF_LINEAR_EXTRUSION", |out| {
                    out.put("'',")?;
                    out.reference(curve)?;
                    out.put(",")?;
                    out.reference(vector)
                })?;
                return Ok((
                    surface,
                    WrittenSurfaceParameters {
                        origin: Point2::origin(),
                        u: Vector2::new([Real::one(), Real::zero()]),
                        v: Vector2::new([Real::zero(), Real::one()]),
                    },
                    false,
                ));
            }
            if profile.kind() == Curve3Kind::Line {
                let start = profile
                    .domain()
                    .represented_start()
                    .map_err(|error| out.site.error(WriteErrorKind::Geometry(error)))?;
                let origin = profile
                    .start()
                    .map_err(|error| out.site.error(WriteErrorKind::Geometry(error)))?;
                let u = profile
                    .derivative_at(&start.clone().into(), 1)
                    .map_err(|error| out.site.error(WriteErrorKind::Geometry(error)))?;
                let (id, mut parameters, reversed) = plane(
                    out,
                    &origin,
                    u.try_coordinates().ok_or_else(|| {
                        out.site.error(WriteErrorKind::Geometry(
                            hyperbrep::GeometryError::UnsupportedSelectedEvaluation,
                        ))
                    })?,
                    direction,
                    scale,
                )?;
                parameters.origin = Point2::origin() - parameters.u.clone() * start;
                return Ok((id, parameters, reversed));
            }
            if let Some(arc) = profile.circular_geometry() {
                let start = profile
                    .domain()
                    .represented_start()
                    .map_err(|error| out.site.error(WriteErrorKind::Geometry(error)))?;
                let axis = arc.x.cross(arc.y);
                if order(
                    &axis.cross(direction).norm_squared(),
                    &Real::zero(),
                    out.site,
                )? != Ordering::Equal
                {
                    return Err(out
                        .site
                        .error(WriteErrorKind::UnsupportedSurface(SurfaceKind::Extrusion)));
                }
                let axial_scale = direction.dot(&axis);
                let axial_order = order(&axial_scale, &Real::zero(), out.site)?;
                if axial_order == Ordering::Equal {
                    return Err(out
                        .site
                        .error(WriteErrorKind::Invalid("singular circular extrusion")));
                }
                let sign = if arc.increasing_angle {
                    Real::one()
                } else {
                    -Real::one()
                };
                let parameters = WrittenSurfaceParameters {
                    origin: Point2::new(arc.angle_at_start - &sign * start, Real::zero()),
                    u: Vector2::new([sign, Real::zero()]),
                    v: Vector2::new([Real::zero(), divide(axial_scale)?]),
                };
                let reversed = arc.increasing_angle == (axial_order == Ordering::Less);
                let id = cylinder(out, arc.center, &axis, arc.x, arc.radius, scale)?;
                return Ok((id, parameters, reversed));
            }
            Err(out
                .site
                .error(WriteErrorKind::UnsupportedSurface(SurfaceKind::Extrusion)))
        }
        kind => Err(out.site.error(WriteErrorKind::UnsupportedSurface(kind))),
    }
}

/// Reference an existing origin and emit a LINE with the given orientation and unit vector magnitude.
pub(super) fn line(out: &mut Output, origin: u64, velocity: &Vector3) -> Result<u64, WriteError> {
    let direction = direction(out, velocity)?;
    let vector = out.entity("VECTOR", |out| {
        out.put("'',")?;
        out.reference(direction)?;
        out.put(",1.")
    })?;
    out.entity("LINE", |out| {
        out.put("'',")?;
        out.reference(origin)?;
        out.put(",")?;
        out.reference(vector)
    })
}
