//! Exact contacts between retained tensor-image curves and further surfaces.
//!
//! A tensor-image curve is `S(c(t))` for a UV source `c` on a positive-weight
//! tensor `S`. A plane or implicit analytic carrier `F` meets it exactly where
//! `c` meets the zero set of the pulled-back polynomial `G = W^k F(S/W)` on the
//! unit square. For a nonzero pullback, Hypercurve intersects the active
//! source with each branch of the decomposition and locates isolated points
//! on it. A cone also requires a nonnegative axial height. Unresolved
//! topology, unsupported pairs and ambiguous knot evaluations propagate
//! before the caller receives a contact set.

use super::curve_implicit::ImplicitCarrier;
use super::curve_plane::assemble;
use super::*;
use crate::reservation::{geometry_vec, push_geometry, reserve_geometry_slot};
use hypercurve::{CurveParameterSet2, CurvePointLocations2};
use hypersolve::BivariatePolynomial;
use hypersolve::CurveResultantParameter::{First, Second};
use hypersolve::bivariate_arithmetic::{
    bivariate_add, bivariate_parameter_derivative, bivariate_scale,
};

/// Complete exact contacts of a tensor-image curve with a plane, sphere,
/// cylinder, cone or ring torus. Returns `None` for other surface families.
pub(super) fn intersect_tensor_image(
    curve: &Curve3,
    image: &TensorCurve3,
    surface: &Surface,
) -> Option<GeometryResult<CurveSurfaceIntersection>> {
    let SurfaceGeometry::RationalBezier(patch) = &image.surface.data.geometry else {
        unreachable!("tensor images retain rational Bézier tensors");
    };
    let cone = match &surface.data.geometry {
        SurfaceGeometry::Cone(cone) => Some(cone),
        _ => None,
    };
    let equation = match &surface.data.geometry {
        SurfaceGeometry::Plane(plane) => match plane_tensor::pullback(plane, patch) {
            Ok((equation, _)) => equation,
            Err(error) => return Some(Err(error)),
        },
        geometry => {
            let carrier = ImplicitCarrier::from_surface(geometry)?;
            let [x, y, z, weight] = match patch
                .homogeneous_controls()
                .and_then(surface_point::tensor_coefficients)
            {
                Ok(maps) => maps,
                Err(error) => return Some(Err(error)),
            };
            match implicit_tensor::pullback(carrier, [&x, &y, &z], &weight) {
                Ok(equation) => equation,
                Err(error) => return Some(Err(error)),
            }
        }
    };
    Some(intersect(curve, image, &equation, cone))
}

/// Transport contacts from the restricted UV source to the spatial chart.
/// A zero polynomial covers the patch before any cone height restriction.
/// Closed spline spans need a unique value at each knot before assembly.
/// A refused contact, overlap or apex-event table discards the attempt.
fn intersect(
    curve: &Curve3,
    image: &TensorCurve3,
    equation: &BivariatePolynomial,
    cone: Option<&ConeSurface>,
) -> GeometryResult<CurveSurfaceIntersection> {
    let mut zero = true;
    for coefficient in equation.coefficients.iter().flatten() {
        if decided_order(compare_reals(
            coefficient,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != Ordering::Equal
        {
            zero = false;
            break;
        }
    }
    let domain = curve.domain();
    if zero {
        if cone.is_none() {
            return Ok(CurveSurfaceIntersection::Contained);
        }
        return finish_contacts(
            curve,
            image,
            cone,
            Vec::new(),
            geometry_vec([domain.clone()])?,
        );
    }
    let set = implicit_tensor::unit_square_zeros(equation)?;
    let inverse = (Real::one() / &image.source_scale).map_err(GeometryError::Numeric)?;
    let offset = -&image.source_offset * &inverse;
    let spatial = |source: &hypercurve::CurveParameter2| -> GeometryResult<Parameter> {
        Parameter::from_curve(source)?.affine_image(&inverse, &offset)
    };
    let source = &image.source;
    let gradient = std::cell::LazyCell::new(|| {
        [First, Second].map(|axis| bivariate_parameter_derivative(equation, axis))
    });
    let mut points = Vec::new();
    let mut overlaps = Vec::new();
    let push = |parameter: Parameter,
                kind: CurveSurfaceContactKind,
                points: &mut Vec<CurveSurfacePoint>|
     -> GeometryResult<()> {
        if !domain.contains(&parameter)? {
            return Ok(());
        }
        let point = curve.point_at(&parameter)?;
        if let Some(cone) = cone
            && point.compare_linear_form(
                &cone.frame.z,
                &cone.frame.z.dot(&Vector3::from(cone.apex.clone())),
            )? == Ordering::Less
        {
            // A root of the double-cone equation on the opposite nappe.
            return Ok(());
        }
        push_geometry(
            points,
            CurveSurfacePoint {
                point,
                parameter,
                kind,
            },
        )
    };
    for branch in &set.curves {
        let intersection = source.intersect_curve(branch)?;
        crate::error::require_complete_intersection(&intersection)?;
        for contact in intersection.contacts() {
            let visit = contact.first().parameter()?;
            let transverse = contact.tangent_cross_sign().map_or_else(
                || contact.is_certified_transverse(),
                |sign| sign != hyperreal::RealSign::Zero,
            );
            let kind = contact_kind(
                source,
                &visit,
                contact.point(),
                equation,
                &gradient,
                transverse,
            )?;
            push(spatial(&visit)?, kind, &mut points)?;
        }
        let mut append_range = |index, range: &hypercurve::CurveParameterRange2| {
            let first = spatial(&source.parameter_from_span(index, range.start())?)?;
            let second = spatial(&source.parameter_from_span(index, range.end())?)?;
            let (start, end) = if first.compare(&second)? == Ordering::Greater {
                (second, first)
            } else {
                (first, second)
            };
            match start.compare(&end)? {
                Ordering::Less => {
                    // A local closed span certifies just one side of a knot.
                    // Check the spatial chart before assembly can merge spans
                    // and hide an ambiguous endpoint inside a larger range.
                    if matches!(
                        source.family(),
                        CurveFamily2::Nurbs | CurveFamily2::PolynomialBSpline
                    ) {
                        curve.point_at(&start)?;
                        curve.point_at(&end)?;
                    }
                    push_geometry(&mut overlaps, ParameterRange::new(start, end)?)?;
                }
                Ordering::Equal => push(start, CurveSurfaceContactKind::Boundary, &mut points)?,
                Ordering::Greater => {}
            }
            Ok::<(), GeometryError>(())
        };
        for overlap in intersection.overlaps() {
            if !overlap.includes_start() || !overlap.includes_end() {
                return Err(GeometryError::UnsupportedIntersection);
            }
            append_range(overlap.first_span_index(), overlap.first_range())?;
        }
        for component in intersection.parameter_components() {
            match component.first_parameters() {
                CurveParameterSet2::Range(range) => {
                    append_range(component.first_span_index(), range)?
                }
                CurveParameterSet2::Single(_) => {
                    return Err(GeometryError::UnsupportedIntersection);
                }
            }
        }
    }
    for isolated in &set.points {
        let mut add_visit = |visit: hypercurve::CurveParameter2| -> GeometryResult<()> {
            let kind = contact_kind(source, &visit, isolated, equation, &gradient, false)?;
            push(spatial(&visit)?, kind, &mut points)
        };
        match source.point_locations(isolated)? {
            CurvePointLocations2::EntireCurve => push_geometry(&mut overlaps, domain.clone())?,
            CurvePointLocations2::Components(parts) => {
                for part in parts {
                    if part.endpoint_inclusion() != [true, true] {
                        return Err(GeometryError::UnsupportedIntersection);
                    }
                    match part.parameters()? {
                        CurveParameterSet2::Single(visit) => add_visit(visit)?,
                        CurveParameterSet2::Range(range) => {
                            let mut a = spatial(range.start())?;
                            let mut b = spatial(range.end())?;
                            if a.compare(&b)?.is_gt() {
                                std::mem::swap(&mut a, &mut b);
                            }
                            for end in [range.start(), range.end()] {
                                if !source.point_at(end)?.coincides_with(isolated)? {
                                    return Err(GeometryError::UnsupportedIntersection);
                                }
                            }
                            push_geometry(&mut overlaps, ParameterRange::new(a, b)?)?;
                        }
                    }
                }
            }
            CurvePointLocations2::Locations(locations) => {
                for location in locations {
                    add_visit(location.parameter()?)?;
                }
            }
        }
    }
    finish_contacts(curve, image, cone, points, overlaps)
}

/// Select the native cone nappe on each closed double-cone overlap. The
/// signed axial height on a continuous generator can change sign only at the
/// apex. Split at the complete apex preimage before choosing a sign in each
/// open interval. Keep isolated apex visits as clipping boundaries.
fn finish_contacts(
    curve: &Curve3,
    image: &TensorCurve3,
    cone: Option<&ConeSurface>,
    mut points: Vec<CurveSurfacePoint>,
    overlaps: Vec<ParameterRange>,
) -> GeometryResult<CurveSurfaceIntersection> {
    let Some(cone) = cone.filter(|_| !overlaps.is_empty()) else {
        return assemble(curve, points, overlaps);
    };
    let SurfaceGeometry::RationalBezier(patch) = &image.surface.data.geometry else {
        unreachable!("tensor images retain rational Bézier tensors");
    };
    let signs = implicit_tensor::cone_height_signs(cone, patch)?;
    if !signs[0] {
        return assemble(curve, points, overlaps);
    }
    if signs == [true, false, false] {
        return assemble(curve, points, Vec::new());
    }
    let apex = GeometricPoint3::from(cone.apex.clone());
    let mut events = Vec::new();
    match curve.parameters_of(&apex)? {
        CurveParameterLocation::EntireDomain => return assemble(curve, points, overlaps),
        CurveParameterLocation::None => {}
        CurveParameterLocation::Parameters(visits) => events = visits,
        CurveParameterLocation::Components(parts) => {
            for part in parts {
                if part.endpoint_inclusion() != [true, true] {
                    return Err(GeometryError::UnsupportedIntersection);
                }
                match part.parameters()? {
                    CurveParameterSet2::Single(p) => push_geometry(&mut events, p.into())?,
                    CurveParameterSet2::Range(r) => {
                        push_geometry(&mut events, r.start().clone().into())?;
                        push_geometry(&mut events, r.end().clone().into())?;
                    }
                }
            }
        }
    }
    if !signs[2] && events.is_empty() {
        return assemble(curve, points, Vec::new());
    }
    // Discontinuous knots need one-sided ownership. A closed spatial range
    // alone cannot encode which germ to retain there.
    let source = image
        .source
        .source_restriction()
        .map_or(&image.source, |(original, _, _)| original);
    if matches!(
        source.family(),
        CurveFamily2::Nurbs | CurveFamily2::PolynomialBSpline
    ) {
        let inverse = (Real::one() / &image.source_scale).map_err(GeometryError::Numeric)?;
        let offset = -&image.source_offset * &inverse;
        for pair in source.native_bezier_fragments()?.windows(2) {
            let previous = pair[0].curve();
            let next = pair[1].curve();
            let (left, right) = (previous.end(), next.start());
            if left == right {
                continue;
            }
            let knot = Parameter::from_real(pair[0].parameter_range().1.clone())
                .affine_image(&inverse, &offset)?;
            for range in &overlaps {
                if range.contains(&knot)?
                    && !hypercurve::CurvePoint2::from(left.clone())
                        .coincides_with(&right.clone().into())?
                {
                    return Err(GeometryError::UnsupportedIntersection);
                }
            }
        }
    }
    let axial_origin = cone.frame.z.dot(&Vector3::from(cone.apex.clone()));
    let mut retained = Vec::new();
    for range in overlaps {
        let mut cuts = geometry_vec([range.start().clone(), range.end().clone()])?;
        for p in &events {
            if !range.contains(p)? {
                continue;
            }
            push_geometry(
                &mut points,
                CurveSurfacePoint {
                    point: apex.clone(),
                    parameter: p.clone(),
                    kind: CurveSurfaceContactKind::Boundary,
                },
            )?;
            for i in 0..cuts.len() {
                match p.compare(&cuts[i])? {
                    Ordering::Less => {
                        reserve_geometry_slot(&mut cuts)?;
                        cuts.insert(i, p.clone());
                        break;
                    }
                    Ordering::Equal => break,
                    Ordering::Greater => {}
                }
            }
        }
        for ends in cuts.windows(2) {
            let interval = hypercurve::CurveParameterRange2::try_new(
                ends[0].curve_parameter(),
                ends[1].curve_parameter(),
            )?;
            let sample = interval.interior_scalar()?;
            if curve
                .point_at(&sample.into())?
                .compare_linear_form(&cone.frame.z, &axial_origin)?
                != Ordering::Less
            {
                push_geometry(
                    &mut retained,
                    ParameterRange::new(ends[0].clone(), ends[1].clone())?,
                )?;
            }
        }
    }
    assemble(curve, points, retained)
}

/// Test a polynomial at the joint UV point, retaining its selected field.
fn vanishes(
    polynomial: &BivariatePolynomial,
    point: &hypercurve::CurvePoint2,
) -> GeometryResult<bool> {
    let test = tensor::pullback_zero_test();
    test(point, polynomial)
}

/// Classify the original residual G along the source. Crossing a component
/// of its zero set proves a simple contact only where ∇G is nonzero.
/// An isolated zero on the chart boundary can also have nonzero gradient.
/// At a smooth vertical event use the regular implicit tangent if the
/// retained graph derivative is unsupported. Singular events without a
/// certified tangent stay blocked. Other failures propagate unchanged.
fn contact_kind(
    source: &Curve2,
    visit: &hypercurve::CurveParameter2,
    point: &hypercurve::CurvePoint2,
    equation: &BivariatePolynomial,
    gradient: &[BivariatePolynomial; 2],
    transverse: bool,
) -> GeometryResult<CurveSurfaceContactKind> {
    let [gu, gv] = gradient;
    let gu_zero = vanishes(gu, point)?;
    let original = source
        .source_restriction()
        .map_or(source, |(original, _, _)| original);
    if gu_zero && vanishes(gv, point)? {
        // The chain rule needs a finite velocity in a regular local chart.
        // At a smooth vertical event the slab coordinate can fail this
        // requirement even though the implicit branch has a regular tangent.
        match source.derivatives_at_side(visit, 1, hypercurve::CurveParameterSide2::Left) {
            Ok(_) => {}
            Err(hypercurve::ExactCurveError::Blocked(blocker))
                if blocker.reason() == hypercurve::UncertaintyReason::Unsupported =>
            {
                original
                    .polynomial_branch()
                    .ok_or(hypercurve::ExactCurveError::Blocked(blocker))?
                    .tangent_direction_at(visit)?;
            }
            Err(error) => return Err(error.into()),
        }
        return Ok(CurveSurfaceContactKind::Repeated);
    }
    if transverse
        && !matches!(
            original.family(),
            CurveFamily2::Nurbs | CurveFamily2::PolynomialBSpline
        )
    {
        return Ok(CurveSurfaceContactKind::Simple);
    }
    if original.polynomial_branch().is_some() {
        // Differentiate G(c(t)) in the original source chart, including any
        // rational image or transform retained by c. The differential owner
        // checks the fiber and its graph denominator before division.
        let image = |second| -> GeometryResult<Curve2> {
            Ok(original.rational_image(&hypercurve::RationalMap2::new(
                [tensor::copy_pullback(equation)?, second],
                BivariatePolynomial::new(geometry_vec([geometry_vec([Real::one()])?])?),
            ))?)
        };
        let residual = image(BivariatePolynomial::new(vec![]))?;
        let sign = match residual.derivatives_at(visit, 1) {
            Ok(derivatives) => derivatives[0].coordinate_sign(hypercurve::Axis2::X)?,
            Err(hypercurve::ExactCurveError::Blocked(blocker))
                if blocker.reason() == hypercurve::UncertaintyReason::Unsupported =>
            {
                // A vertical graph event can be smooth in another chart.
                // Pair G with u when Gu vanishes (so Gv is nonzero), or v
                // otherwise. The resulting Jacobian is invertible here,
                // preserving a regular tangent even at a repeated contact.
                let complement = if gu_zero {
                    BivariatePolynomial::new(geometry_vec([
                        Vec::new(),
                        geometry_vec([Real::one()])?,
                    ])?)
                } else {
                    BivariatePolynomial::new(geometry_vec([geometry_vec([
                        Real::zero(),
                        Real::one(),
                    ])?])?)
                };
                let chart = image(complement)?;
                chart
                    .polynomial_branch()
                    .ok_or(hypercurve::ExactCurveError::Blocked(blocker))?
                    .tangent_direction_at(visit)?
                    .coordinate_sign(hypercurve::Axis2::X)?
            }
            Err(error) => return Err(error.into()),
        };
        return Ok(super::curve_plane::classify_derivative(sign));
    }
    // A knot may have two incident velocities. A single stationary side is
    // sufficient for a repeated contact even if the other side crosses.
    for side in [
        hypercurve::CurveParameterSide2::Left,
        hypercurve::CurveParameterSide2::Right,
    ] {
        let tangent = source.derivatives_at_side(visit, 1, side)?;
        let zero = if let Some(uv) = point.coordinates() {
            let [a, b] = gradient
                .each_ref()
                .map(|g| hypersolve::exact_factor::bivariate_evaluate_exact(g, uv.x(), uv.y()));
            tangent[0].compare_linear_form(&a, &b, &Real::zero())? == Ordering::Equal
        } else if let Some((dx, dy)) = tangent[0].represented_coordinates() {
            vanishes(
                &bivariate_add(
                    &bivariate_scale(tensor::copy_pullback(gu)?, dx),
                    &bivariate_scale(tensor::copy_pullback(gv)?, dy),
                ),
                point,
            )?
        } else {
            return Err(GeometryError::UnsupportedIntersection);
        };
        if zero {
            return Ok(CurveSurfaceContactKind::Repeated);
        }
    }
    Ok(CurveSurfaceContactKind::Simple)
}
