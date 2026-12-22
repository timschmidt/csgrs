//! Exact inverse queries on spatial curves, including selected roots.

use super::{
    AngleChart, AngularLifts, Curve3, CurveParameterLocation, EllipseArc3, Line3, NurbsCurve3,
    RationalBezier3, any_proved, control_coordinate, decided_order,
    decompose_nurbs_into_bezier_segments, ellipse_arc_parameters_at_angle, points_equal,
};
use crate::reservation::{geometry_vec, push_geometry, reserved_geometry_buffer};
use crate::{GeometricPoint3, GeometryError, GeometryResult, Parameter, Point3, Real, Vector3};
use hypercurve::{
    Curve2, CurveLocation2, CurvePointLocations2, Point2 as CurvePoint2, RationalBezier2,
};
use hyperlimit::{PredicateOutcome, compare_reals, point3_equal};
use std::cmp::Ordering;

/// Locate a represented point on a finite line using one certified nonzero direction
/// component. A mismatch on either remaining coordinate excludes the point.
pub(super) fn locate_line_parameter(
    curve: &Curve3,
    line: &Line3,
    point: &Point3,
) -> GeometryResult<CurveParameterLocation> {
    let direction = &line.end - &line.start;
    let offset = point - &line.start;
    let parameter_axis = nonzero_line_axis(&direction)?;
    let parameter = (&offset.0[parameter_axis] / &direction.0[parameter_axis])
        .map_err(GeometryError::Numeric)?;
    if !curve.domain().contains_real(&parameter)? {
        return Ok(CurveParameterLocation::None);
    }
    let mut incidence = Ok(());
    for axis in 0..3 {
        if axis == parameter_axis {
            continue;
        }
        let left = &offset.0[axis] * &direction.0[parameter_axis];
        let right = &offset.0[parameter_axis] * &direction.0[axis];
        match decided_order(compare_reals(&left, &right, crate::STRICT_PREDICATES)) {
            Ok(Ordering::Equal) => {}
            Ok(_) => return Ok(CurveParameterLocation::None),
            Err(error) if incidence.is_ok() => incidence = Err(error),
            Err(_) => {}
        }
    }
    incidence?;
    Ok(CurveParameterLocation::Parameters(geometry_vec([
        parameter.into(),
    ])?))
}

/// Select the first certified nonzero component. If no component supplies a chart,
/// report the first undecided comparison, or degeneracy when all three are zero.
fn nonzero_line_axis(direction: &Vector3) -> GeometryResult<usize> {
    let mut unresolved = None;
    for (axis, component) in direction.0.iter().enumerate() {
        match decided_order(compare_reals(
            component,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        )) {
            Ok(Ordering::Equal) => {}
            Ok(_) => return Ok(axis),
            Err(error) => {
                unresolved.get_or_insert(error);
            }
        }
    }
    Err(unresolved.unwrap_or(GeometryError::DegenerateLine))
}

/// Propose roots in a varying planar projection, then check the omitted spatial
/// coordinate at each same parameter. A constant curve contributes its entire domain.
pub(super) fn locate_rational_bezier_parameters(
    curve: &Curve3,
    rational: &RationalBezier3,
    point: &GeometricPoint3,
) -> GeometryResult<CurveParameterLocation> {
    let mut unresolved = None;
    for axes in [(0, 1), (0, 2), (1, 2)] {
        match projected_bezier_locations(rational, point, axes) {
            Ok(Some(locations)) => {
                return verify_bezier_locations(curve, rational, point, axes, locations);
            }
            Ok(None) => {}
            Err(error) if error.allows_alternative_proof() => {
                unresolved.get_or_insert(error);
            }
            Err(error) => return Err(error),
        }
    }
    if let Some(error) = unresolved {
        return Err(error);
    }
    if point.coincides_with(&rational.control_points[0].clone().into())? {
        Ok(CurveParameterLocation::EntireDomain)
    } else {
        Ok(CurveParameterLocation::None)
    }
}

/// A constant projection supplies no chart. For a varying projection return its
/// complete list of visits, including an empty list when it excludes the point.
fn projected_bezier_locations(
    rational: &RationalBezier3,
    point: &GeometricPoint3,
    (first_axis, second_axis): (usize, usize),
) -> GeometryResult<Option<Vec<CurveLocation2>>> {
    let first = &rational.control_points[0];
    let varies = any_proved(rational.control_points[1..].iter().flat_map(|control| {
        [first_axis, second_axis].into_iter().map(move |axis| {
            decided_order(compare_reals(
                control_coordinate(control, axis),
                control_coordinate(first, axis),
                crate::STRICT_PREDICATES,
            ))
            .map(|order| !order.is_eq())
        })
    }))?;
    if !varies {
        return Ok(None);
    }
    let projected = project_bezier(rational, (first_axis, second_axis))?;
    let query = if let Some(coordinates) = point.try_coordinates() {
        CurvePoint2::new(
            control_coordinate(coordinates, first_axis).clone(),
            control_coordinate(coordinates, second_axis).clone(),
        )
        .into()
    } else {
        let axes = [Vector3::x(), Vector3::y(), Vector3::z()];
        point.projected_to_plane_frame(&Point3::origin(), &axes[first_axis], &axes[second_axis])?
    };
    match projected.point_locations(&query)? {
        CurvePointLocations2::Locations(locations) => Ok(Some(locations)),
        CurvePointLocations2::EntireCurve | CurvePointLocations2::Components(_) => {
            Err(GeometryError::UnsupportedParameterLocation)
        }
    }
}

/// Certify the spatial image at each projected parameter, retaining the same
/// root selector for the omitted coordinate and the returned parameter.
fn verify_bezier_locations(
    curve: &Curve3,
    rational: &RationalBezier3,
    point: &GeometricPoint3,
    (first_axis, second_axis): (usize, usize),
    locations: Vec<CurveLocation2>,
) -> GeometryResult<CurveParameterLocation> {
    let mut parameters = Vec::new();
    let mut remaining_projection = None;
    let remaining_axis = 3 - first_axis - second_axis;
    for location in locations {
        // One unit-chart span: local and authored parameters agree.
        let parameter = location.local_parameter();
        let incident = if point.try_coordinates().is_none() {
            let selected = Parameter::from_curve(parameter)?;
            // A complete planar inverse only proposes spatial candidates.
            // The original three-coordinate image validates each one.
            curve.point_at(&selected)?.coincides_with(point)?
        } else if let Some(value) = parameter.scalar() {
            // Preserve the represented-value path without constructing
            // another projected carrier or a selected point image.
            points_equal(
                &curve.evaluate_real(value)?,
                point.try_coordinates().expect("represented branch"),
            )?
        } else if let Some(constant) = &rational.constant_coordinates[remaining_axis] {
            decided_order(compare_reals(
                constant,
                control_coordinate(
                    point.try_coordinates().expect("represented branch"),
                    remaining_axis,
                ),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Equal
        } else {
            // Replay the missing coordinate at the SAME selected root.
            // Independent projection roots need not describe one 3D point.
            if remaining_projection.is_none() {
                remaining_projection =
                    Some(project_bezier(rational, (first_axis, remaining_axis))?);
            }
            let query = CurvePoint2::new(
                control_coordinate(
                    point.try_coordinates().expect("represented branch"),
                    first_axis,
                )
                .clone(),
                control_coordinate(
                    point.try_coordinates().expect("represented branch"),
                    remaining_axis,
                )
                .clone(),
            );
            remaining_projection
                .as_ref()
                .expect("projection initialized above")
                .point_at(parameter)?
                .coincides_with(&query.into())?
        };
        if incident {
            push_geometry(
                &mut parameters,
                if let Some(native) = parameter.as_bezier_parameter() {
                    Parameter::from_bezier(native.clone())
                } else {
                    Parameter::from_curve(parameter)?
                },
            )?;
        }
    }
    if parameters.is_empty() {
        Ok(CurveParameterLocation::None)
    } else {
        Ok(CurveParameterLocation::Parameters(parameters))
    }
}

/// Project the two selected control coordinates with the original positive weights and unit chart.
fn project_bezier(
    rational: &RationalBezier3,
    (first_axis, second_axis): (usize, usize),
) -> GeometryResult<Curve2> {
    let mut controls = reserved_geometry_buffer(rational.control_points.len())?;
    controls.extend(rational.control_points.iter().map(|control| {
        CurvePoint2::new(
            control_coordinate(control, first_axis).clone(),
            control_coordinate(control, second_axis).clone(),
        )
    }));
    let mut weights = reserved_geometry_buffer(rational.weights.len())?;
    weights.extend_from_slice(&rational.weights);
    Ok(Curve2::from(RationalBezier2::try_new(controls, weights)?))
}

/// Map each Bézier preimage into its knot span and deduplicate isolated seam parameters.
/// Constant spans retain closed intervals and neighboring incident visits as separate components.
pub(super) fn locate_nurbs_parameters(
    nurbs: &NurbsCurve3,
    point: &GeometricPoint3,
) -> GeometryResult<CurveParameterLocation> {
    let first = &nurbs.control_points[0];
    let varies = any_proved(
        nurbs.control_points[1..]
            .iter()
            .map(|control| points_equal(control, first).map(|equal| !equal)),
    )?;
    if !varies {
        return if point.coincides_with(&nurbs.control_points[0].clone().into())? {
            Ok(CurveParameterLocation::EntireDomain)
        } else {
            Ok(CurveParameterLocation::None)
        };
    }
    let segments = decompose_nurbs_into_bezier_segments(nurbs)?;
    let mut parameters: Vec<Parameter> = Vec::new();
    let mut constant_spans = Vec::new();
    for (index, (segment, domain)) in segments.iter().enumerate() {
        match segment.parameters_of(point)? {
            CurveParameterLocation::None => {}
            CurveParameterLocation::Parameters(local_parameters) => {
                let span = domain.end() - domain.start();
                for local in local_parameters {
                    let global = local.affine_image(&span, domain.start())?;
                    let mut duplicate = false;
                    for existing in &parameters {
                        if existing.compare(&global)? == Ordering::Equal {
                            duplicate = true;
                            break;
                        }
                    }
                    if !duplicate {
                        push_geometry(&mut parameters, global)?;
                    }
                }
            }
            CurveParameterLocation::EntireDomain => push_geometry(&mut constant_spans, index)?,
            CurveParameterLocation::Components(_) => {
                return Err(GeometryError::UnsupportedParameterLocation);
            }
        }
    }
    if !constant_spans.is_empty() {
        let mut components = Vec::new();
        for (index, (_, domain)) in segments.iter().enumerate() {
            let mut append = |local| -> GeometryResult<()> {
                push_geometry(
                    &mut components,
                    hypercurve::CurveLocationComponent2::from_span_parameters(
                        index,
                        domain.start().clone(),
                        domain.end().clone(),
                        local,
                        [true, true],
                    )?,
                )
            };
            if constant_spans.contains(&index) {
                append(hypercurve::CurveParameterSet2::Range(
                    hypercurve::CurveParameterRange2::unit(),
                ))?;
                continue;
            }
            let inverse =
                (Real::one() / (domain.end() - domain.start())).map_err(GeometryError::Numeric)?;
            let offset = -domain.start() * &inverse;
            let range = crate::ParameterRange::from(domain.clone());
            for parameter in &parameters {
                if range.contains(parameter)? {
                    append(hypercurve::CurveParameterSet2::Single(
                        parameter.affine_image(&inverse, &offset)?.curve_parameter(),
                    ))?;
                }
            }
        }
        return Ok(CurveParameterLocation::Components(components));
    }
    if parameters.is_empty() {
        Ok(CurveParameterLocation::None)
    } else {
        Ok(CurveParameterLocation::Parameters(parameters))
    }
}

/// Compare both represented endpoints before attempting an inverse angle.
fn ellipse_arc_endpoint_parameters(
    curve: &Curve3,
    point: &Point3,
) -> GeometryResult<Vec<Parameter>> {
    let start = point3_equal(&curve.start()?, point, crate::STRICT_PREDICATES).value();
    let end = point3_equal(&curve.end()?, point, crate::STRICT_PREDICATES).value();
    angular_endpoint_parameters(curve.domain(), start, end)
}

/// A regular conic or rotation traverses at most one turn at unit angular
/// speed. When one endpoint matches and the other comparison is undecided,
/// the exact width determines whether the point is visited twice. An empty
/// list leaves incidence unresolved until the caller checks the interior.
fn angular_endpoint_parameters(
    domain: &crate::ParameterRange,
    start: Option<bool>,
    end: Option<bool>,
) -> GeometryResult<Vec<Parameter>> {
    let both = match (start, end) {
        (Some(true), Some(true)) => domain.start().compare(domain.end())? != Ordering::Equal,
        (Some(true), None) | (None, Some(true)) => super::spans_one_period(
            domain.represented_start()?,
            domain.represented_end()?,
            &Real::tau(),
        )?,
        _ => false,
    };
    if both {
        geometry_vec([domain.start().clone(), domain.end().clone()])
    } else if start == Some(true) {
        geometry_vec([domain.start().clone()])
    } else if end == Some(true) {
        geometry_vec([domain.end().clone()])
    } else {
        Ok(Vec::new())
    }
}

/// Recover an orbit's visits without normalizing the radial frame. Endpoint
/// identity works on selected points too. For other queries a certified
/// mismatch of either height or squared radius excludes the entire orbit.
pub(super) fn locate_rotation_parameters(
    curve: &Curve3,
    rotation: &super::RotationCurve3,
    point: &GeometricPoint3,
) -> GeometryResult<CurveParameterLocation> {
    let mut unresolved = None;
    let mut endpoint = |parameter: &Real| match rotation
        .point_at(parameter)
        .and_then(|p| p.coincides_with(point))
    {
        Ok(equal) => Ok(Some(equal)),
        Err(error) if error.allows_alternative_proof() => {
            unresolved.get_or_insert(error);
            Ok(None)
        }
        Err(error) => Err(error),
    };
    let visits = angular_endpoint_parameters(
        curve.domain(),
        endpoint(rotation.domain.start())?,
        endpoint(rotation.domain.end())?,
    )?;
    if !visits.is_empty() {
        return Ok(CurveParameterLocation::Parameters(visits));
    }
    let (Some(origin), Some(query)) = (rotation.origin.try_coordinates(), point.try_coordinates())
    else {
        return Err(unresolved.unwrap_or(GeometryError::UnsupportedParameterLocation));
    };
    let a = origin - &rotation.axis_origin;
    let b = query - &rotation.axis_origin;
    let axis = &rotation.axis;
    let tangent = axis.cross(&a);
    let rotated_tangent = axis.cross(&b);
    if any_proved(
        [
            (axis.dot(&a), axis.dot(&b)),
            (tangent.norm_squared(), rotated_tangent.norm_squared()),
        ]
        .into_iter()
        .map(|(lhs, rhs)| {
            decided_order(compare_reals(&lhs, &rhs, crate::STRICT_PREDICATES))
                .map(|order| !order.is_eq())
        }),
    )? {
        return Ok(CurveParameterLocation::None);
    }
    // The two arguments are r² sin(theta) and r² cos(theta). Construction
    // proves a unit axis and r² > 0, so the common factor preserves phase.
    let angle = AngleChart::Periodic.atan2(tangent.dot(&b), tangent.dot(&rotated_tangent))?;
    let parameter = Real::from(rotation.angle_direction) * (angle - &rotation.angle_offset);
    angular_visits(super::angular_parameter_lifts(
        &parameter,
        &rotation.domain,
    )?)
}

/// Check endpoints first, then certify the plane and normalized ellipse equation
/// before recovering angular parameters in the finite chart.
pub(super) fn locate_ellipse_arc_parameters(
    curve: &Curve3,
    arc: &EllipseArc3,
    point: &Point3,
) -> GeometryResult<CurveParameterLocation> {
    let endpoints = ellipse_arc_endpoint_parameters(curve, point)?;
    if !endpoints.is_empty() {
        return Ok(CurveParameterLocation::Parameters(endpoints));
    }

    let relative = point - &arc.center;
    let x_coordinate = arc.x.dot(&relative);
    let y_coordinate = arc.y.dot(&relative);
    let represented = arc.x.clone() * &x_coordinate + arc.y.clone() * &y_coordinate;
    match compare_reals(
        &(&relative - &represented).norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ) {
        PredicateOutcome::Decided {
            value: Ordering::Equal,
            ..
        } => {}
        PredicateOutcome::Decided { .. } => return Ok(CurveParameterLocation::None),
        PredicateOutcome::Unknown { needed, stage } => {
            return Err(GeometryError::PredicateUnresolved { needed, stage });
        }
    }
    let normalized_x = (x_coordinate / &arc.x_radius).map_err(GeometryError::Numeric)?;
    let normalized_y = (y_coordinate / &arc.y_radius).map_err(GeometryError::Numeric)?;
    let normalized_radius_squared = &normalized_x * &normalized_x + &normalized_y * &normalized_y;
    match compare_reals(
        &normalized_radius_squared,
        &Real::one(),
        crate::STRICT_PREDICATES,
    ) {
        PredicateOutcome::Decided {
            value: Ordering::Equal,
            ..
        } => {}
        PredicateOutcome::Decided { .. } => return Ok(CurveParameterLocation::None),
        PredicateOutcome::Unknown { needed, stage } => {
            return Err(GeometryError::PredicateUnresolved { needed, stage });
        }
    }
    ellipse_arc_parameters_at_point(curve, arc, normalized_x, normalized_y)
}

/// Arc parameters of a point the caller has already proved to lie on the
/// arc's whole conic (in its plane and on its equation), such as an exact
/// root of the conic's pulled-back equation. Endpoint identity is still
/// preferred when decided, and the arc's own angular domain is applied
/// exactly; only the redundant membership predicates are skipped.
pub(super) fn locate_ellipse_arc_parameters_on_conic(
    curve: &Curve3,
    arc: &EllipseArc3,
    point: &Point3,
) -> GeometryResult<CurveParameterLocation> {
    let endpoints = ellipse_arc_endpoint_parameters(curve, point)?;
    if !endpoints.is_empty() {
        return Ok(CurveParameterLocation::Parameters(endpoints));
    }
    let relative = point - &arc.center;
    let normalized_x = (arc.x.dot(&relative) / &arc.x_radius).map_err(GeometryError::Numeric)?;
    let normalized_y = (arc.y.dot(&relative) / &arc.y_radius).map_err(GeometryError::Numeric)?;
    ellipse_arc_parameters_at_point(curve, arc, normalized_x, normalized_y)
}

/// Lift a normalized on-conic direction to every matching finite-chart parameter.
/// An undecided principal quadrant can still have a certified phase modulo a turn.
fn ellipse_arc_parameters_at_point(
    curve: &Curve3,
    arc: &EllipseArc3,
    normalized_x: Real,
    normalized_y: Real,
) -> GeometryResult<CurveParameterLocation> {
    let angle = AngleChart::Periodic.atan2(normalized_y, normalized_x)?;
    angular_visits(ellipse_arc_parameters_at_angle(curve, arc, angle)?)
}

/// Reserve exactly the isolated visits proved by the phase calculation.
/// A refused buffer cannot become a missing phase or a partial seam.
fn angular_visits(parameters: AngularLifts) -> GeometryResult<CurveParameterLocation> {
    let visits = match parameters {
        AngularLifts::Empty => return Ok(CurveParameterLocation::None),
        AngularLifts::Single(value) => geometry_vec([Parameter::from_real(value)])?,
        AngularLifts::Seam(pair) => geometry_vec(pair.map(Parameter::from_real))?,
    };
    Ok(CurveParameterLocation::Parameters(visits))
}

#[cfg(test)]
mod tests;
