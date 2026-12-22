//! Exact plane sections of positive-weight bilinear patches.
//!
//! Work on the unit square for both Bézier and clamped degree-one
//! NURBS inputs. The residual numerator is bilinear because the
//! denominator is strictly positive. Preserve isolated images, whole
//! rulings and every retained graph interval. Restore the authored
//! knot chart before returning a spline section.

use super::*;
use crate::reservation::{geometry_vec, push_geometry, reserved_geometry_buffer};

/// Borrow the two rows of a validated patch without copying a spline
/// into a second Bézier surface. Each row contains two u controls.
struct Patch<'a> {
    /// Affine spatial corners in increasing v, then u order.
    control_points: &'a [Vec<Point3>],
    /// Matching positive homogeneous weights.
    weights: &'a [Vec<Real>],
}

impl<'a> Patch<'a> {
    /// Accept exactly two points and weights on each of two rows.
    /// The owning surface constructor already checked positivity.
    fn new(control_points: &'a [Vec<Point3>], weights: &'a [Vec<Real>]) -> Option<Self> {
        if control_points.len() != 2
            || weights.len() != 2
            || control_points
                .iter()
                .zip(weights)
                .any(|(row, w)| row.len() != 2 || w.len() != 2)
        {
            return None;
        }
        Some(Self {
            control_points,
            weights,
        })
    }
}

/// Classify the weighted plane residual on a positive-weight 2×2 patch.
/// A zero hull gives containment. Boundary zeros can survive as isolated
/// points or entire edges. Mixed signs require a bounded graph, possibly
/// split at a denominator zero, with any isolated corner retained separately.
/// Other net sizes decline this specialization.
pub(super) fn intersect(
    plane: &PlaneSurface,
    control_points: &[Vec<Point3>],
    weights: &[Vec<Real>],
) -> GeometryResult<SurfaceSurfaceIntersection> {
    let surface =
        &Patch::new(control_points, weights).ok_or(GeometryError::UnsupportedIntersection)?;

    let normal = plane.u.cross(&plane.v);
    let signed_value = |point: &Point3| normal.dot(&(point - &plane.origin));
    let values = [
        [
            signed_value(&surface.control_points[0][0]) * &surface.weights[0][0],
            signed_value(&surface.control_points[0][1]) * &surface.weights[0][1],
        ],
        [
            signed_value(&surface.control_points[1][0]) * &surface.weights[1][0],
            signed_value(&surface.control_points[1][1]) * &surface.weights[1][1],
        ],
    ];
    let sign = |value: &Real| {
        decided_order(compare_reals(
            value,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))
    };
    let orders = [
        sign(&values[0][0])?,
        sign(&values[0][1])?,
        sign(&values[1][0])?,
        sign(&values[1][1])?,
    ];
    if orders.iter().all(|order| *order == Ordering::Greater)
        || orders.iter().all(|order| *order == Ordering::Less)
    {
        return Ok(SurfaceSurfaceIntersection::None);
    }
    if orders.iter().all(|order| *order == Ordering::Equal) {
        return Ok(SurfaceSurfaceIntersection::ContainedSurface(
            SurfaceIntersectionOperand::Second,
        ));
    }
    if let Some(intersection) =
        sign_definite_bilinear_boundary_intersection(plane, surface, &orders)?
    {
        return Ok(intersection);
    }

    for parameter_axis in [TensorAxis::V, TensorAxis::U] {
        let Some((graph, sign)) = bilinear_plane_parameter_graph(&values, parameter_axis)? else {
            continue;
        };
        let pcurve = if rational_curve_bounds_inside_unit_square(&graph)? {
            graph
        } else {
            clip_rational_bilinear_parameter_graph(&values, &orders, parameter_axis, sign)?
        };
        return Ok(SurfaceSurfaceIntersection::Curve(Box::new(
            rational_bilinear_section(plane, surface, pcurve)?,
        )));
    }
    let result = intersect_plane_bilinear_pole_branches(plane, surface, &values)?;
    // With mixed signs, a zero corner is isolated in UV exactly when its
    // two edge neighbors have the same strict sign. The opposite corner
    // then has the other sign and the remaining branch crosses both far
    // edges. Both graph denominators change sign in this case.
    let SurfaceSurfaceIntersection::Curve(branch) = result else {
        return Ok(result);
    };
    if let Some(index) = (0..4).find(|&i| {
        orders[i] == Ordering::Equal
            && orders[i ^ 1] != Ordering::Equal
            && orders[i ^ 1] == orders[i ^ 2]
    }) {
        let corner = bilinear_corner(surface, index);
        if !bilinear_branch_revisits_corner(&branch, &corner)? {
            return Ok(SurfaceSurfaceIntersection::Components(Box::new(
                SurfaceIntersectionComponents::new(
                    geometry_vec([corner.into()])?,
                    Vec::new(),
                    geometry_vec([*branch])?,
                ),
            )));
        }
    }
    Ok(SurfaceSurfaceIntersection::Curve(branch))
}

/// Test whether the second branch also visits the isolated UV corner's
/// spatial image C. Reflect the chart so C is at (0,0). On the other branch
/// divide the homogeneous plane equation by uv. The ratios (1−u)/u and
/// (1−v)/v then run along a closed segment between the two axis intercepts.
/// In the spatial numerator relative to C the corner term vanishes, leaving
/// an affine function of these same ratios. Its zero lies on the segment
/// exactly when the endpoint displacements straddle zero. Positive weights
/// preserve this test under dehomogenization. The branch itself may be curved.
fn bilinear_branch_revisits_corner(
    branch: &SurfaceIntersectionCurve,
    corner: &Point3,
) -> GeometryResult<bool> {
    match hyperlimit::point_on_segment3(
        &branch.curve().start()?,
        &branch.curve().end()?,
        corner,
        crate::STRICT_PREDICATES,
    ) {
        PredicateOutcome::Decided { value, .. } => Ok(value),
        PredicateOutcome::Unknown { needed, stage } => {
            Err(GeometryError::PredicateUnresolved { needed, stage })
        }
    }
}

/// Read the zero set from the four corner signs in row order. The caller
/// has excluded strict separation and complete containment. With one weak
/// sign, only basis functions supported on zero controls can contribute.
/// Mixed signs return `None` here so the caller can solve the interior.
fn sign_definite_bilinear_boundary_intersection(
    plane: &PlaneSurface,
    surface: &Patch<'_>,
    orders: &[Ordering; 4],
) -> GeometryResult<Option<SurfaceSurfaceIntersection>> {
    let has_positive = orders.contains(&Ordering::Greater);
    let has_negative = orders.contains(&Ordering::Less);
    if has_positive && has_negative {
        return Ok(None);
    }

    let zeros = [
        orders[0] == Ordering::Equal,
        orders[1] == Ordering::Equal,
        orders[2] == Ordering::Equal,
        orders[3] == Ordering::Equal,
    ];
    let zero_count = zeros.iter().filter(|zero| **zero).count();
    debug_assert!((1..=3).contains(&zero_count));
    match zero_count {
        1 => {
            let index = zeros
                .iter()
                .position(|zero| *zero)
                .expect("one sign-definite bilinear zero");
            Ok(Some(SurfaceSurfaceIntersection::Point(Box::new(
                (bilinear_corner(surface, index)).into(),
            ))))
        }
        2 if zeros[0] && zeros[1] => Ok(Some(SurfaceSurfaceIntersection::Curve(Box::new(
            rational_bilinear_iso_section(plane, surface, SurfaceIsoAxis::U, &Real::zero())?,
        )))),
        2 if zeros[2] && zeros[3] => Ok(Some(SurfaceSurfaceIntersection::Curve(Box::new(
            rational_bilinear_iso_section(plane, surface, SurfaceIsoAxis::U, &Real::one())?,
        )))),
        2 if zeros[0] && zeros[2] => Ok(Some(SurfaceSurfaceIntersection::Curve(Box::new(
            rational_bilinear_iso_section(plane, surface, SurfaceIsoAxis::V, &Real::zero())?,
        )))),
        2 if zeros[1] && zeros[3] => Ok(Some(SurfaceSurfaceIntersection::Curve(Box::new(
            rational_bilinear_iso_section(plane, surface, SurfaceIsoAxis::V, &Real::one())?,
        )))),
        2 => {
            // Only opposite corners remain. They can coincide on a folded patch.
            let (i, j) = if zeros[0] { (0, 3) } else { (1, 2) };
            let first = bilinear_corner(surface, i);
            let second = bilinear_corner(surface, j);
            Ok(Some(if points_equal(&first, &second)? {
                SurfaceSurfaceIntersection::Point(Box::new(first.into()))
            } else {
                SurfaceSurfaceIntersection::Points(geometry_vec([first.into(), second.into()])?)
            }))
        }
        3 => {
            let nonzero = zeros
                .iter()
                .position(|zero| !*zero)
                .expect("one nonzero sign-definite bilinear corner");
            let constant = if nonzero < 2 {
                Real::one()
            } else {
                Real::zero()
            };
            let horizontal =
                rational_bilinear_iso_section(plane, surface, SurfaceIsoAxis::U, &constant)?;
            let constant = if nonzero % 2 == 0 {
                Real::one()
            } else {
                Real::zero()
            };
            let vertical =
                rational_bilinear_iso_section(plane, surface, SurfaceIsoAxis::V, &constant)?;
            Ok(Some(SurfaceSurfaceIntersection::Curves(geometry_vec([
                horizontal, vertical,
            ])?)))
        }
        _ => unreachable!("all-zero bilinear relations are handled as overlap"),
    }
}

/// Clone corner 2v + u of a two-row patch, with u and v each zero or one.
fn bilinear_corner(surface: &Patch<'_>, index: usize) -> Point3 {
    surface.control_points[index / 2][index % 2].clone()
}

/// Compose the bounded quadratic UV graph with its patch. Attach the plane
/// projection and the original tensor graph to the same spatial parameter.
/// An unavailable exact composition fails explicitly.
fn rational_bilinear_section(
    plane: &PlaneSurface,
    surface: &Patch<'_>,
    pcurve: Curve2,
) -> GeometryResult<SurfaceIntersectionCurve> {
    let spatial = compose(surface, &pcurve)?.ok_or(GeometryError::UnsupportedIntersection)?;
    Ok(SurfaceIntersectionCurve::new(
        spatial.clone(),
        SurfaceIntersectionPcurve::plane_projection(spatial, plane),
        SurfaceIntersectionPcurve::retained_curve(pcurve)?,
    ))
}

/// Restrict a pole-free graph with mixed corner signs to the closed square.
/// Write F(t,s) = A(t) + D(t)s, with t free and D of fixed strict sign.
/// The two affine inequalities requiring F(t,0) and F(t,1) to bracket zero
/// cut out one interval. Mixed signs give an interior zero, hence positive
/// length. A whole edge would force a one-sided hull or a zero of D.
///
/// At each excluded end the two residuals have the same strict sign.
/// Moving inwards, the first edge to reach zero is s = 0 if that sign
/// matches D, otherwise s = 1. Use that exact zero in the new controls
/// to avoid expanding a subdivision of the unrestricted rational curve.
/// An undecided cut or failure to certify the restricted graph propagates.
fn clip_rational_bilinear_parameter_graph(
    values: &[[Real; 2]; 2],
    orders: &[Ordering; 4],
    axis: TensorAxis,
    denominator_sign: Ordering,
) -> GeometryResult<Curve2> {
    let corner = |t: usize, s: usize| {
        let (u, v) = axis.exchange_if_v(t, s);
        (&values[v][u], orders[2 * v + u])
    };
    let endpoint = |t| -> GeometryResult<(Real, Real, Real)> {
        let (offset, sign) = corner(t, 0);
        let (opposite, opposite_sign) = corner(t, 1);
        if sign == Ordering::Equal || sign != opposite_sign {
            let parameter = if t == 0 { Real::zero() } else { Real::one() };
            return Ok((parameter, offset.clone(), opposite - offset));
        }
        let edge = usize::from(sign != denominator_sign);
        let cut = linear_root_in_unit_interval(corner(0, edge).0, corner(1, edge).0)?
            .ok_or(GeometryError::UnsupportedIntersection)?;
        let other = linear_value(corner(0, 1 - edge).0, corner(1, 1 - edge).0, &cut);
        if edge == 0 {
            Ok((cut, Real::zero(), other))
        } else {
            Ok((cut, other.clone(), -other))
        }
    };
    let (start, start_offset, start_denominator) = endpoint(0)?;
    let (end, end_offset, end_denominator) = endpoint(1)?;
    let (graph, _) = bilinear_parameter_graph_from_endpoints(
        start_offset,
        end_offset,
        start_denominator,
        end_denominator,
        &start,
        &end,
        axis,
    )?
    .ok_or(GeometryError::UnsupportedIntersection)?;
    Ok(graph)
}

/// Try one full unit-interval graph and return its original denominator sign.
/// A denominator without a common strict endpoint sign needs another chart.
pub(super) fn bilinear_plane_parameter_graph(
    values: &[[Real; 2]; 2],
    parameter_axis: TensorAxis,
) -> GeometryResult<Option<(Curve2, Ordering)>> {
    let coefficients = bilinear_graph_coefficients(values, parameter_axis);
    bilinear_parameter_graph_from_endpoints(
        coefficients.first_offset,
        coefficients.second_offset,
        coefficients.first_denominator,
        coefficients.second_denominator,
        &Real::zero(),
        &Real::one(),
        parameter_axis,
    )
}

/// Endpoint values of `offset(t) + denominator(t) * s = 0`.
/// Both functions are affine in the free parameter t. The other coordinate
/// s can be recovered by division only off denominator zeros.
struct BilinearGraphCoefficients {
    /// Residual at (t, s) = (0, 0).
    first_offset: Real,
    /// Residual at (t, s) = (1, 0).
    second_offset: Real,
    /// Change from s = 0 to s = 1 at t = 0.
    first_denominator: Real,
    /// Change from s = 0 to s = 1 at t = 1.
    second_denominator: Real,
}

/// Read offsets and differences across rows for free v or columns for free u.
fn bilinear_graph_coefficients(
    values: &[[Real; 2]; 2],
    parameter_axis: TensorAxis,
) -> BilinearGraphCoefficients {
    match parameter_axis {
        TensorAxis::V => BilinearGraphCoefficients {
            first_offset: values[0][0].clone(),
            second_offset: values[1][0].clone(),
            first_denominator: &values[0][1] - &values[0][0],
            second_denominator: &values[1][1] - &values[1][0],
        },
        TensorAxis::U => BilinearGraphCoefficients {
            first_offset: values[0][0].clone(),
            second_offset: values[0][1].clone(),
            first_denominator: &values[1][0] - &values[0][0],
            second_denominator: &values[1][1] - &values[0][1],
        },
    }
}

/// Build the quadratic homogeneous graph over a pole-free parameter interval.
/// Form (tD, −A, D) directly for the equation A(t) + sD(t) = 0.
/// The middle numerator of tD averages the two cross products of endpoint
/// values. This avoids dividing the middle control by its weight only to
/// multiply it back during substitution into the patch. Normalize the
/// common sign so every weight is positive. A zero
/// or sign change declines this chart. Return the original denominator
/// sign alongside the normalized curve. Arithmetic failures propagate.
fn bilinear_parameter_graph_from_endpoints(
    first_offset: Real,
    second_offset: Real,
    first_denominator: Real,
    second_denominator: Real,
    first_parameter: &Real,
    second_parameter: &Real,
    parameter_axis: TensorAxis,
) -> GeometryResult<Option<(Curve2, Ordering)>> {
    let first_order = decided_order(compare_reals(
        &first_denominator,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))?;
    let second_order = decided_order(compare_reals(
        &second_denominator,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))?;
    let sign = match (first_order, second_order) {
        (Ordering::Greater, Ordering::Greater) => Real::one(),
        (Ordering::Less, Ordering::Less) => -Real::one(),
        _ => return Ok(None),
    };
    let control = |free: Real, solved: Real, weight: Real| {
        let (u, v) = parameter_axis.exchange_if_v(free, solved);
        hypercurve::HomogeneousControl2::new(&sign * u, &sign * v, &sign * weight)
    };
    let middle = control(
        ((first_parameter * &second_denominator + second_parameter * &first_denominator)
            / Real::from(2))
        .map_err(GeometryError::Numeric)?,
        ((-&first_offset - &second_offset) / Real::from(2)).map_err(GeometryError::Numeric)?,
        ((&first_denominator + &second_denominator) / Real::from(2))
            .map_err(GeometryError::Numeric)?,
    );
    let graph = RationalBezier2::from_homogeneous_controls(geometry_vec([
        control(
            first_parameter * &first_denominator,
            -first_offset,
            first_denominator,
        ),
        middle,
        control(
            second_parameter * &second_denominator,
            -second_offset,
            second_denominator,
        ),
    ])?)?;
    Ok(Some((Curve2::from(graph), first_order)))
}

/// Split at the exact roots for a pole and for the solved coordinate reaching
/// zero or one. Each open cell has constant membership, decided at its midpoint.
/// A shared factor needs an entire ruling. Return positive-length branches
/// here and leave isolated corner classification to the caller.
fn intersect_plane_bilinear_pole_branches(
    plane: &PlaneSurface,
    surface: &Patch<'_>,
    values: &[[Real; 2]; 2],
) -> GeometryResult<SurfaceSurfaceIntersection> {
    for parameter_axis in [TensorAxis::V, TensorAxis::U] {
        let coefficients = bilinear_graph_coefficients(values, parameter_axis);
        let first_offset = &coefficients.first_offset;
        let second_offset = &coefficients.second_offset;
        let first_denominator = &coefficients.first_denominator;
        let second_denominator = &coefficients.second_denominator;
        let first_denominator_order = decided_order(compare_reals(
            first_denominator,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))?;
        let second_denominator_order = decided_order(compare_reals(
            second_denominator,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))?;
        if first_denominator_order == Ordering::Equal && second_denominator_order == Ordering::Equal
        {
            continue;
        }
        if let Some(pole) = linear_root_in_unit_interval(first_denominator, second_denominator)?
            && decided_order(compare_reals(
                &linear_value(first_offset, second_offset, &pole),
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Equal
        {
            return factorized_bilinear_sections(
                plane,
                surface,
                parameter_axis,
                &pole,
                &coefficients,
            );
        }

        // Two endpoints and at most one zero on each opposite edge.
        // A denominator zero needs another slot only inside the interval.
        let interior_pole = matches!(
            (first_denominator_order, second_denominator_order),
            (Ordering::Less, Ordering::Greater) | (Ordering::Greater, Ordering::Less)
        );
        let mut boundaries = reserved_geometry_buffer(4 + usize::from(interior_pole))?;
        boundaries.extend([Real::zero(), Real::one()]);
        for (first, second) in [
            (first_offset, second_offset),
            (
                &(first_offset + first_denominator),
                &(second_offset + second_denominator),
            ),
            (first_denominator, second_denominator),
        ] {
            if let Some(root) = linear_root_in_unit_interval(first, second)? {
                insert_sorted_real_unique(&mut boundaries, root)?;
            }
        }

        let mut sections = Vec::new();
        for interval in boundaries.windows(2) {
            let start = &interval[0];
            let end = &interval[1];
            if decided_order(compare_reals(start, end, crate::STRICT_PREDICATES))? != Ordering::Less
            {
                continue;
            }
            let midpoint = ((start + end) / Real::from(2)).map_err(GeometryError::Numeric)?;
            let midpoint_denominator =
                linear_value(first_denominator, second_denominator, &midpoint);
            if decided_order(compare_reals(
                &midpoint_denominator,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Equal
            {
                continue;
            }
            let midpoint_solved = (-linear_value(first_offset, second_offset, &midpoint)
                / midpoint_denominator)
                .map_err(GeometryError::Numeric)?;
            if decided_order(compare_reals(
                &midpoint_solved,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Less
                || decided_order(compare_reals(
                    &midpoint_solved,
                    &Real::one(),
                    crate::STRICT_PREDICATES,
                ))? == Ordering::Greater
            {
                continue;
            }

            let start_denominator = linear_value(first_denominator, second_denominator, start);
            let end_denominator = linear_value(first_denominator, second_denominator, end);
            let Some((pcurve, _)) = bilinear_parameter_graph_from_endpoints(
                linear_value(first_offset, second_offset, start),
                linear_value(first_offset, second_offset, end),
                start_denominator,
                end_denominator,
                start,
                end,
                parameter_axis,
            )?
            else {
                return Err(GeometryError::UnsupportedIntersection);
            };
            push_geometry(
                &mut sections,
                rational_bilinear_section(plane, surface, pcurve)?,
            )?;
        }
        if !sections.is_empty() {
            return match sections.len() {
                1 => Ok(SurfaceSurfaceIntersection::Curve(Box::new(
                    sections.pop().expect("one retained bilinear pole branch"),
                ))),
                _ => Ok(SurfaceSurfaceIntersection::Curves(sections)),
            };
        }
    }
    Err(GeometryError::UnsupportedIntersection)
}

/// Retain the whole ruling at a common zero of both affine coefficients.
/// Evaluate their ratio at a different endpoint to locate the second
/// constant-coordinate line, retaining it only inside the closed square.
fn factorized_bilinear_sections(
    plane: &PlaneSurface,
    surface: &Patch<'_>,
    parameter_axis: TensorAxis,
    pole: &Real,
    coefficients: &BilinearGraphCoefficients,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    let pole_iso_axis = match parameter_axis {
        TensorAxis::V => SurfaceIsoAxis::U,
        TensorAxis::U => SurfaceIsoAxis::V,
    };
    let ruling = rational_bilinear_iso_section(plane, surface, pole_iso_axis, pole)?;

    let sample = if decided_order(compare_reals(pole, &Real::zero(), crate::STRICT_PREDICATES))?
        == Ordering::Equal
    {
        Real::one()
    } else {
        Real::zero()
    };
    let sample_denominator = linear_value(
        &coefficients.first_denominator,
        &coefficients.second_denominator,
        &sample,
    );
    if decided_order(compare_reals(
        &sample_denominator,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Equal
    {
        let solved = (-linear_value(
            &coefficients.first_offset,
            &coefficients.second_offset,
            &sample,
        ) / sample_denominator)
            .map_err(GeometryError::Numeric)?;
        if decided_order(compare_reals(
            &solved,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != Ordering::Less
            && decided_order(compare_reals(
                &solved,
                &Real::one(),
                crate::STRICT_PREDICATES,
            ))? != Ordering::Greater
        {
            let solved_iso_axis = match parameter_axis {
                TensorAxis::V => SurfaceIsoAxis::V,
                TensorAxis::U => SurfaceIsoAxis::U,
            };
            let crossing = rational_bilinear_iso_section(plane, surface, solved_iso_axis, &solved)?;
            return Ok(SurfaceSurfaceIntersection::Curves(geometry_vec([
                ruling, crossing,
            ])?));
        }
    }
    Ok(SurfaceSurfaceIntersection::Curve(Box::new(ruling)))
}

/// Copy one two-by-two net for the owned iso-curve constructor.
/// Check row storage and the outer list before publishing the carrier.
fn copy_net<T: Clone>(rows: &[Vec<T>]) -> GeometryResult<Vec<Vec<T>>> {
    let mut net = reserved_geometry_buffer(rows.len())?;
    for row in rows {
        let mut copy = reserved_geometry_buffer(row.len())?;
        copy.extend_from_slice(row);
        net.push(copy);
    }
    Ok(net)
}

/// Extract the exact spatial iso-curve and record its plane projection
/// and straight unit-square pcurve. The named axis varies along the ruling.
fn rational_bilinear_iso_section(
    plane: &PlaneSurface,
    surface: &Patch<'_>,
    axis: SurfaceIsoAxis,
    constant: &Real,
) -> GeometryResult<SurfaceIntersectionCurve> {
    let carrier = Surface::rational_bezier(
        copy_net(surface.control_points)?,
        copy_net(surface.weights)?,
    )?;
    let spatial = carrier.iso_curve(axis, constant)?;
    let pcurve = match axis {
        SurfaceIsoAxis::U => Curve2::from(LineSeg2::try_new(
            CurvePoint2::new(Real::zero(), constant.clone()),
            CurvePoint2::new(Real::one(), constant.clone()),
        )?),
        SurfaceIsoAxis::V => Curve2::from(LineSeg2::try_new(
            CurvePoint2::new(constant.clone(), Real::zero()),
            CurvePoint2::new(constant.clone(), Real::one()),
        )?),
    };
    Ok(SurfaceIntersectionCurve::new(
        spatial.clone(),
        SurfaceIntersectionPcurve::plane_projection(spatial, plane),
        SurfaceIntersectionPcurve::retained_curve(pcurve)?,
    ))
}

/// Solve an affine interpolation for its unique zero in the closed unit interval.
/// Constant functions, including zero, have no unique root. Division and
/// undecided range tests propagate.
fn linear_root_in_unit_interval(first: &Real, second: &Real) -> GeometryResult<Option<Real>> {
    let delta = second - first;
    if decided_order(compare_reals(
        &delta,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Equal
    {
        return Ok(None);
    }
    let root = (-first / delta).map_err(GeometryError::Numeric)?;
    if decided_order(compare_reals(
        &root,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Less
        || decided_order(compare_reals(&root, &Real::one(), crate::STRICT_PREDICATES))?
            == Ordering::Greater
    {
        Ok(None)
    } else {
        Ok(Some(root))
    }
}

/// Evaluate the affine interpolant of the values at zero and one without clamping.
fn linear_value(first: &Real, second: &Real, parameter: &Real) -> Real {
    first + (second - first) * parameter
}

/// Try to certify containment of a rational Bézier from its entire bounding box.
/// A different representation, an inconclusive box proof or a protruding
/// bound sends the graph to clipping. Propagate invalid input, resource
/// failures and undecided comparisons on an available box.
pub(super) fn rational_curve_bounds_inside_unit_square(curve: &Curve2) -> GeometryResult<bool> {
    let Some(CurveGeometry2::RationalBezier(curve)) = curve.geometry() else {
        return Ok(false);
    };
    let bounds = match curve.certified_bounds().map_err(GeometryError::from) {
        Ok(bounds) => bounds,
        Err(error) if error.allows_alternative_proof() => return Ok(false),
        Err(error) => return Err(error),
    };
    for point in [bounds.min(), bounds.max()] {
        for coordinate in [point.x(), point.y()] {
            if decided_order(compare_reals(
                coordinate,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Less
                || decided_order(compare_reals(
                    coordinate,
                    &Real::one(),
                    crate::STRICT_PREDICATES,
                ))? == Ordering::Greater
            {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// Substitute a rational quadratic UV graph into a weighted bilinear surface.
/// The products of U, V, W−U and W−V give four homogeneous corner factors.
/// Their weighted sum and spatial numerator yield a rational quartic.
/// Incompatible shapes or chart families return `None`. The caller owns
/// parameter containment. Division and weight validation failures propagate.
pub(crate) fn rational_bilinear_parameter_curve(
    surface_points: &[Vec<Point3>],
    surface_weights: &[Vec<Real>],
    pcurve: &Curve2,
) -> GeometryResult<Option<Curve3>> {
    let Some(surface) = Patch::new(surface_points, surface_weights) else {
        return Ok(None);
    };
    compose(&surface, pcurve)
}

/// Lift one rational quadratic on an already checked net. Keep all
/// five quartic controls and weights in the same parameter order.
/// A failed projection or reservation discards the entire lift.
fn compose(surface: &Patch<'_>, pcurve: &Curve2) -> GeometryResult<Option<Curve3>> {
    let surface_points = surface.control_points;
    let surface_weights = surface.weights;
    let Some(CurveGeometry2::RationalBezier(graph)) = pcurve.geometry() else {
        return Ok(None);
    };
    if graph.degree() != 2 {
        return Ok(None);
    }
    let u: [Real; 3] = std::array::from_fn(|index| graph.homogeneous_controls()[index].x().clone());
    let v: [Real; 3] = std::array::from_fn(|index| graph.homogeneous_controls()[index].y().clone());
    let w: [Real; 3] = std::array::from_fn(|index| graph.weights()[index].clone());
    let w_minus_u = std::array::from_fn(|index| &w[index] - &u[index]);
    let w_minus_v = std::array::from_fn(|index| &w[index] - &v[index]);
    let coefficients = [
        quadratic_bernstein_product(&w_minus_u, &w_minus_v)?,
        quadratic_bernstein_product(&u, &w_minus_v)?,
        quadratic_bernstein_product(&w_minus_u, &v)?,
        quadratic_bernstein_product(&u, &v)?,
    ];
    let corners = [
        &surface_points[0][0],
        &surface_points[0][1],
        &surface_points[1][0],
        &surface_points[1][1],
    ];
    let corner_weights = [
        &surface_weights[0][0],
        &surface_weights[0][1],
        &surface_weights[1][0],
        &surface_weights[1][1],
    ];
    let curve_weights: [Real; 5] = std::array::from_fn(|index| {
        corner_weights
            .iter()
            .zip(&coefficients)
            .fold(Real::zero(), |sum, (weight, coefficients)| {
                sum + *weight * &coefficients[index]
            })
    });
    let mut controls = reserved_geometry_buffer(curve_weights.len())?;
    for index in 0..5 {
        let numerator = corners.iter().zip(corner_weights).zip(&coefficients).fold(
            Vector3::zero(),
            |sum, ((point, weight), coefficients)| {
                sum + Vector3::from((*point).clone()) * (weight * &coefficients[index])
            },
        );
        controls.push(Point3::new(
            (&numerator.0[0] / &curve_weights[index]).map_err(GeometryError::Numeric)?,
            (&numerator.0[1] / &curve_weights[index]).map_err(GeometryError::Numeric)?,
            (&numerator.0[2] / &curve_weights[index]).map_err(GeometryError::Numeric)?,
        ));
    }
    Ok(Some(Curve3::rational_bezier(
        controls,
        geometry_vec(curve_weights)?,
    )?))
}

/// Multiply two degree-two Bernstein polynomials using the quartic binomial
/// weights. Keep all five coefficients even if the product drops degree.
fn quadratic_bernstein_product(first: &[Real; 3], second: &[Real; 3]) -> GeometryResult<[Real; 5]> {
    Ok([
        &first[0] * &second[0],
        ((&first[0] * &second[1] + &first[1] * &second[0]) / Real::from(2))
            .map_err(GeometryError::Numeric)?,
        ((&first[0] * &second[2]
            + Real::from(4) * &first[1] * &second[1]
            + &first[2] * &second[0])
            / Real::from(6))
        .map_err(GeometryError::Numeric)?,
        ((&first[1] * &second[2] + &first[2] * &second[1]) / Real::from(2))
            .map_err(GeometryError::Numeric)?,
        &first[2] * &second[2],
    ])
}

/// Map all tensor traces, including those alongside points, back to the native
/// knot rectangle. Spatial points and the plane chart are already in place.
/// The owned section stays private until every remap succeeds.
pub(super) fn intersect_nurbs(
    plane: &PlaneSurface,
    surface: &NurbsSurface,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    if surface.u_degree != 1 || surface.v_degree != 1 {
        return Err(GeometryError::UnsupportedIntersection);
    }
    let mut intersection = intersect(plane, &surface.control_points, &surface.weights)?;
    let u_start = surface.u_knots[surface.u_degree].clone();
    let u_span = &surface.u_knots[surface.control_points[0].len()] - &u_start;
    let v_start = surface.v_knots[surface.v_degree].clone();
    let v_span = &surface.v_knots[surface.control_points.len()] - &v_start;
    let sections = match &mut intersection {
        SurfaceSurfaceIntersection::Curve(section) => std::slice::from_mut(section.as_mut()),
        SurfaceSurfaceIntersection::Curves(sections) => sections.as_mut_slice(),
        SurfaceSurfaceIntersection::Components(parts) => parts.surface_curves.as_mut_slice(),
        _ => return Ok(intersection),
    };
    for section in sections {
        remap_unit_tensor_pcurve(
            &mut section.second_pcurve,
            &u_start,
            &u_span,
            &v_start,
            &v_span,
        )?;
    }
    Ok(intersection)
}

/// Send each retained line or rational graph to the authored knot intervals.
/// Apply translation times the homogeneous weight to each numerator. Preserve
/// the spatial correspondence and reject other mapping or curve families.
fn remap_unit_tensor_pcurve(
    pcurve: &mut SurfaceIntersectionPcurve,
    u_start: &Real,
    u_span: &Real,
    v_start: &Real,
    v_span: &Real,
) -> GeometryResult<()> {
    let SurfaceIntersectionPcurveMapping::RetainedCurve { curve } = &mut pcurve.mapping else {
        return Err(GeometryError::UnsupportedIntersection);
    };
    let map = |point: &CurvePoint2| {
        CurvePoint2::new(u_start + u_span * point.x(), v_start + v_span * point.y())
    };
    *curve = match curve.geometry() {
        Some(CurveGeometry2::Line(line)) => {
            Curve2::from(LineSeg2::try_new(map(line.start()), map(line.end()))?)
        }
        Some(CurveGeometry2::RationalBezier(curve)) => {
            let mut controls = reserved_geometry_buffer(curve.homogeneous_controls().len())?;
            for control in curve.homogeneous_controls() {
                controls.push(hypercurve::HomogeneousControl2::new(
                    u_start * control.weight() + u_span * control.x(),
                    v_start * control.weight() + v_span * control.y(),
                    control.weight().clone(),
                ));
            }
            let Classification::Decided(curve) =
                crate::error::classified(RationalBezier2::from_homogeneous_controls(controls))?
            else {
                return Err(GeometryError::UnsupportedIntersection);
            };
            Curve2::from(curve)
        }
        _ => return Err(GeometryError::UnsupportedIntersection),
    };
    Ok(())
}
