//! Exact arithmetic and geometric support for topology certificates.

use super::*;
use std::cmp::Ordering;

/// Recover the common positive edge scale from a nondegenerate first
/// edge and check every corresponding vertex relative to vertex zero.
/// Translation cancels in these differences. Incompatibility returns
/// `None` so the convex proof can run. An unresolved comparison or
/// invalid quotient propagates.
pub(super) fn certified_homothetic_loft_scale(
    lower: &[CurvePoint2],
    upper: &[CurvePoint2],
) -> Result<Option<Real>, GeometryError> {
    if lower.len() != upper.len() || lower.len() < 3 {
        return Ok(None);
    }
    let lower_dx = lower[1].x() - lower[0].x();
    let lower_dy = lower[1].y() - lower[0].y();
    let upper_dx = upper[1].x() - upper[0].x();
    let upper_dy = upper[1].y() - upper[0].y();
    let scale = if decided_model_order(compare_reals(
        &lower_dx,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != std::cmp::Ordering::Equal
    {
        (upper_dx / &lower_dx).map_err(GeometryError::Numeric)?
    } else {
        (upper_dy / &lower_dy).map_err(GeometryError::Numeric)?
    };
    if decided_model_order(compare_reals(
        &scale,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != std::cmp::Ordering::Greater
    {
        return Ok(None);
    }
    for index in 0..lower.len() {
        for (actual, expected) in [
            (
                upper[index].x() - upper[0].x(),
                &scale * (lower[index].x() - lower[0].x()),
            ),
            (
                upper[index].y() - upper[0].y(),
                &scale * (lower[index].y() - lower[0].y()),
            ),
        ] {
            if decided_model_order(compare_reals(&actual, &expected, crate::STRICT_PREDICATES))?
                != std::cmp::Ordering::Equal
            {
                return Ok(None);
            }
        }
    }
    Ok(Some(scale))
}

/// Test consecutive edge turns in two corresponding rings. For each
/// turn the determinant at fraction `t` has coefficients multiplying
/// `(1-t)²`, `t(1-t)` and `t²`. Positive outer coefficients and a
/// nonnegative middle one keep every turn positive, including endpoints.
/// Starting from a simple convex cap this preserves the turning number
/// throughout the span. Return false when this sufficient test fails.
pub(super) fn certified_convex_loft_interpolation(
    lower: &[CurvePoint2],
    upper: &[CurvePoint2],
) -> Result<bool, GeometryError> {
    if lower.len() != upper.len() || lower.len() < 3 {
        return Ok(false);
    }
    let edge = |points: &[CurvePoint2], index: usize| {
        let next = (index + 1) % points.len();
        (
            points[next].x() - points[index].x(),
            points[next].y() - points[index].y(),
        )
    };
    let cross =
        |first: &(Real, Real), second: &(Real, Real)| &first.0 * &second.1 - &first.1 * &second.0;
    for index in 0..lower.len() {
        let next = (index + 1) % lower.len();
        let lower_edge = edge(lower, index);
        let lower_next = edge(lower, next);
        let upper_edge = edge(upper, index);
        let upper_next = edge(upper, next);
        let lower_turn = cross(&lower_edge, &lower_next);
        let upper_turn = cross(&upper_edge, &upper_next);
        let mixed_turn = cross(&lower_edge, &upper_next) + cross(&upper_edge, &lower_next);
        if decided_model_order(compare_reals(
            &lower_turn,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != std::cmp::Ordering::Greater
            || decided_model_order(compare_reals(
                &upper_turn,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? != std::cmp::Ordering::Greater
            || decided_model_order(compare_reals(
                &mixed_turn,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == std::cmp::Ordering::Less
        {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Integrate signed shoelace area between equally sized, cyclically
/// matched rings. The endpoint squares integrate to 1/3 and the mixed
/// product to 1/6, before halving the shoelace sum. The caller supplies
/// span width and world volume scale separately.
pub(super) fn loft_parameter_area_integral(
    lower: &[CurvePoint2],
    upper: &[CurvePoint2],
) -> Result<Real, GeometryError> {
    let cross =
        |first: &CurvePoint2, second: &CurvePoint2| first.x() * second.y() - first.y() * second.x();
    let mut lower_twice_area = Real::zero();
    let mut upper_twice_area = Real::zero();
    let mut mixed = Real::zero();
    for index in 0..lower.len() {
        let next = (index + 1) % lower.len();
        lower_twice_area += cross(&lower[index], &lower[next]);
        upper_twice_area += cross(&upper[index], &upper[next]);
        mixed += cross(&lower[index], &upper[next]) + cross(&upper[index], &lower[next]);
    }
    ((Real::from(2) * lower_twice_area + mixed + Real::from(2) * upper_twice_area) / Real::from(12))
        .map_err(GeometryError::Numeric)
}

/// Interpolate corresponding vertices at the selected fraction in
/// `[0, 1]`. For a certified counterclockwise convex section a single
/// negative side excludes the point. A zero side denotes boundary only
/// after all other edges pass. Propagate unresolved signs.
pub(super) fn classify_convex_loft_section(
    lower: &[CurvePoint2],
    upper: &[CurvePoint2],
    parameter: &Real,
    point: &CurvePoint2,
) -> Result<ContourPointLocation, GeometryError> {
    let one_minus = Real::one() - parameter;
    let interpolate = |index: usize| {
        CurvePoint2::new(
            &one_minus * lower[index].x() + parameter * upper[index].x(),
            &one_minus * lower[index].y() + parameter * upper[index].y(),
        )
    };
    let mut boundary = false;
    for index in 0..lower.len() {
        let start = interpolate(index);
        let end = interpolate((index + 1) % lower.len());
        let side = (end.x() - start.x()) * (point.y() - start.y())
            - (end.y() - start.y()) * (point.x() - start.x());
        match decided_model_order(compare_reals(
            &side,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? {
            std::cmp::Ordering::Less => return Ok(ContourPointLocation::Outside),
            std::cmp::Ordering::Equal => boundary = true,
            std::cmp::Ordering::Greater => {}
        }
    }
    Ok(if boundary {
        ContourPointLocation::Boundary
    } else {
        ContourPointLocation::Inside
    })
}

/// Require strict contour interior. A boundary hit fails containment,
/// while an uncertain classification preserves its reason as an error.
pub(super) fn classification_is_inside(
    classification: Classification<ContourPointLocation>,
) -> Result<bool, BuildError> {
    match classification {
        Classification::Decided(ContourPointLocation::Inside) => Ok(true),
        Classification::Decided(_) => Ok(false),
        Classification::Uncertain(reason) => Err(BuildError::Geometry(
            GeometryError::PlanarClassificationUnresolved(reason),
        )),
    }
}

/// Solve the two-axis Gram system for orthogonal projection into a
/// nondegenerate plane chart. The axes need not be orthogonal. A caller
/// requiring incidence must prove it separately. Division errors propagate.
pub(super) fn project_point_to_plane_frame(
    point: &Point3,
    origin: &Point3,
    u: &Vector3,
    v: &Vector3,
) -> Result<CurvePoint2, BuildError> {
    let displacement = point - origin;
    let uu = u.dot(u);
    let uv = u.dot(v);
    let vv = v.dot(v);
    let du = displacement.dot(u);
    let dv = displacement.dot(v);
    let determinant = &uu * &vv - &uv * &uv;
    Ok(CurvePoint2::new(
        ((&du * &vv - &dv * &uv) / &determinant).map_err(GeometryError::Numeric)?,
        ((&dv * &uu - &du * &uv) / determinant).map_err(GeometryError::Numeric)?,
    ))
}

/// Check corresponding controls after translation and weights up to
/// one common factor. Both validated Bézier records have one positive
/// weight per control. This compares parameterizations directly and
/// does not search for degree elevations or reversals.
pub(super) fn translated_rational_bezier_data_equal(
    actual_points: &[Point3],
    actual_weights: &[Real],
    expected_points: &[Point3],
    expected_weights: &[Real],
    offset: &Vector3,
) -> Result<bool, BuildError> {
    if actual_points.len() != expected_points.len()
        || actual_weights.len() != expected_weights.len()
        || actual_points.is_empty()
    {
        return Ok(false);
    }
    let weight_scale =
        (&actual_weights[0] / &expected_weights[0]).map_err(GeometryError::Numeric)?;
    for ((actual_point, actual_weight), (expected_point, expected_weight)) in actual_points
        .iter()
        .zip(actual_weights)
        .zip(expected_points.iter().zip(expected_weights))
    {
        if !points_equal(actual_point, &(expected_point.clone() + offset))?
            || !real_values_equal(actual_weight, &(expected_weight * &weight_scale))?
        {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Compare two nonempty validated positive weight sequences up to the
/// ratio of their leading entries. Unequal lengths or a mismatched weight
/// return false. Division and undecided equalities propagate.
pub(super) fn rational_bezier_weights_proportional(
    actual: &[Real],
    expected: &[Real],
) -> Result<bool, BuildError> {
    if actual.len() != expected.len() || actual.is_empty() {
        return Ok(false);
    }
    let scale = (&actual[0] / &expected[0]).map_err(GeometryError::Numeric)?;
    for (actual, expected) in actual.iter().zip(expected) {
        if !real_values_equal(actual, &(expected * &scale))? {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Translate a retained curve by shifting its defining points or
/// transporting its source image. Preserve parameter order, spline knots,
/// weights and direction data. Fail if exact reconstruction fails.
pub(super) fn translated_curve(curve: &Curve3, offset: &Vector3) -> Result<Curve3, BuildError> {
    match curve.exact_data() {
        Curve3ExactData::AffineImage(_) | Curve3ExactData::Rotation(_) => {
            Ok(curve.transformed(&Matrix4::affine_translation(offset.0.clone()))?)
        }
        Curve3ExactData::Translation(line) => Ok(Curve3::translation(
            line.origin
                .transformed(&Matrix4::affine_translation(offset.0.clone()))?,
            line.displacement,
        )?),
        Curve3ExactData::PlanarImage(mut image) => {
            image.origin = image.origin + offset;
            Ok(Curve3::from_planar_image(*image)?)
        }
        Curve3ExactData::TensorImage(image) => Ok(image.translated(offset)?),
        Curve3ExactData::Line(data) => Ok(Curve3::line(data.start + offset, data.end + offset)?),
        Curve3ExactData::RationalBezier {
            control_points,
            weights,
        } => Ok(Curve3::rational_bezier(
            control_points
                .into_iter()
                .map(|point| point + offset)
                .collect(),
            weights,
        )?),
        Curve3ExactData::Nurbs {
            degree,
            control_points,
            weights,
            knots,
        } => Ok(Curve3::nurbs(
            degree,
            control_points
                .into_iter()
                .map(|point| point + offset)
                .collect(),
            weights,
            knots,
        )?),
        Curve3ExactData::EllipseArc(mut data) => {
            data.center = data.center + offset;
            Ok(Curve3::from_exact_data(Curve3ExactData::EllipseArc(data))?)
        }
    }
}

/// Return the constant norm of the profile tangent crossed with the
/// extrusion direction for a line or a circle extruded along its normal.
/// Other profiles need an independent area proof. Exact derivative and
/// predicate errors propagate.
pub(super) fn extrusion_constant_area_scale(
    profile: &Curve3,
    direction: &Vector3,
) -> Result<Option<Real>, BuildError> {
    let constant = match profile.exact_data() {
        Curve3ExactData::Line(_) => true,
        Curve3ExactData::EllipseArc(data) if data.circle => {
            let normal = data.x.cross(&data.y);
            real_values_equal(&direction.cross(&normal).norm_squared(), &Real::zero())?
        }
        _ => false,
    };
    if !constant {
        return Ok(None);
    }
    Ok(Some(
        profile
            .derivative_at(&profile.domain().represented_start()?.clone().into(), 1)?
            .require_coordinates()?
            .cross(direction)
            .norm_squared()
            .sqrt()
            .map_err(GeometryError::Numeric)?,
    ))
}

/// Recognize a nontrivial straight image of a positive-weight Bézier
/// or clamped NURBS curve. Require endpoint interpolation, collinearity
/// and nondecreasing projections of every control along the chord.
/// This permits stationary parameters and proves no backtracking.
/// Unknown comparisons fail the query.
pub(super) fn certified_monotone_line_curve_image(curve: &Curve3) -> Result<bool, BuildError> {
    let control_points = match curve.exact_data() {
        Curve3ExactData::RationalBezier { control_points, .. }
        | Curve3ExactData::Nurbs { control_points, .. } => control_points,
        _ => return Ok(false),
    };
    let start = curve.evaluate_real(curve.domain().represented_start()?)?;
    let end = curve.evaluate_real(curve.domain().represented_end()?)?;
    if !points_equal(
        control_points
            .first()
            .expect("validated spline has control points"),
        &start,
    )? || !points_equal(
        control_points
            .last()
            .expect("validated spline has control points"),
        &end,
    )? {
        return Ok(false);
    }
    let direction = &end - &start;
    let length_squared = direction.norm_squared();
    if decided_model_order(compare_reals(
        &length_squared,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != std::cmp::Ordering::Greater
    {
        return Ok(false);
    }
    let mut previous_projection = Real::zero();
    for control in control_points {
        let relative = control - &start;
        if decided_model_order(compare_reals(
            &relative.cross(&direction).norm_squared(),
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != std::cmp::Ordering::Equal
        {
            return Ok(false);
        }
        let projection = relative.dot(&direction);
        if decided_model_order(compare_reals(
            &projection,
            &previous_projection,
            crate::STRICT_PREDICATES,
        ))? == std::cmp::Ordering::Less
            || decided_model_order(compare_reals(
                &projection,
                &length_squared,
                crate::STRICT_PREDICATES,
            ))? == std::cmp::Ordering::Greater
        {
            return Ok(false);
        }
        previous_projection = projection;
    }
    Ok(true)
}

/// Proves that `|C'(u) × direction|` integrates to
/// `|(C(end) - C(start)) × direction|`.
///
/// Coplanar controls keep every cross product on one fixed normal. Positive
/// rational Bézier and NURBS bases are normalized totally-positive bases, so
/// nondecreasing transverse control projections certify a nonnegative
/// derivative over the complete native domain without sampling.
pub(super) fn certified_monotone_planar_extrusion_image(
    curve: &Curve3,
    direction: &Vector3,
) -> Result<bool, BuildError> {
    let control_points = match curve.exact_data() {
        Curve3ExactData::RationalBezier { control_points, .. }
        | Curve3ExactData::Nurbs { control_points, .. } => control_points,
        _ => return Ok(false),
    };
    let start = curve.evaluate_real(curve.domain().represented_start()?)?;
    let end = curve.evaluate_real(curve.domain().represented_end()?)?;
    if !points_equal(
        control_points
            .first()
            .expect("validated spline has control points"),
        &start,
    )? || !points_equal(
        control_points
            .last()
            .expect("validated spline has control points"),
        &end,
    )? {
        return Ok(false);
    }
    let chord = &end - &start;
    let normal = chord.cross(direction);
    if decided_model_order(compare_reals(
        &normal.norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != std::cmp::Ordering::Greater
    {
        return Ok(false);
    }
    let transverse = direction.cross(&normal);
    let end_projection = chord.dot(&transverse);
    if decided_model_order(compare_reals(
        &end_projection,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != std::cmp::Ordering::Greater
    {
        return Ok(false);
    }
    let mut previous_projection = Real::zero();
    for control in control_points {
        let relative = control - &start;
        if !real_values_equal(&relative.dot(&normal), &Real::zero())? {
            return Ok(false);
        }
        let projection = relative.dot(&transverse);
        if decided_model_order(compare_reals(
            &projection,
            &previous_projection,
            crate::STRICT_PREDICATES,
        ))? == std::cmp::Ordering::Less
            || decided_model_order(compare_reals(
                &projection,
                &end_projection,
                crate::STRICT_PREDICATES,
            ))? == std::cmp::Ordering::Greater
        {
            return Ok(false);
        }
        previous_projection = projection;
    }
    Ok(true)
}

/// Parallelogram spanned by a verified affine control grid, together
/// with the weight tests needed to interpret a trim in its chart.
pub(super) struct AffineTensorImage {
    /// Norm of the cross product of the spatial grid axes.
    pub(super) spatial_area: Real,
    /// Product of the native parameter spans before trimming.
    pub(super) parameter_area: Real,
    /// Equal weights establish an affine parameterization.
    pub(super) constant_weights: bool,
    /// Rank one permits independent rational changes of speed.
    pub(super) separable_weights: bool,
}

/// Scale the unsigned doubled trim area by the constant Jacobian for
/// uniform weights. With positive rank-one weights the two axes may
/// run at variable speeds, so use the parallelogram only for full
/// coverage. The caller supplies validated, nonoverlapping trims inside
/// the native domain. Return `None` when these shortcuts do not apply.
pub(super) fn affine_tensor_face_area(
    data: &SurfaceExactData,
    parameter_double_area: &Real,
) -> Result<Option<Real>, BuildError> {
    let Some(image) = affine_tensor_image(data)? else {
        return Ok(None);
    };
    if image.constant_weights {
        let double_area = (parameter_double_area * image.spatial_area / image.parameter_area)
            .map_err(GeometryError::Numeric)?;
        return Ok(Some(
            (double_area / Real::from(2)).map_err(GeometryError::Numeric)?,
        ));
    }
    if !image.separable_weights
        || !real_values_equal(
            parameter_double_area,
            &(Real::from(2) * &image.parameter_area),
        )?
    {
        return Ok(None);
    }
    Ok(Some(image.spatial_area))
}

/// Test a validated Bézier or clamped NURBS net for an affine grid
/// at Bernstein or normalized Greville coordinates. Record the native
/// domain area and weight properties separately. A planar grid alone
/// does not imply a constant Jacobian. Other supports return `None`.
pub(super) fn affine_tensor_image(
    data: &SurfaceExactData,
) -> Result<Option<AffineTensorImage>, BuildError> {
    match data {
        SurfaceExactData::RationalBezier {
            control_points,
            weights,
        } => {
            let u_count = control_points[0].len();
            let v_count = control_points.len();
            let u_denominator =
                Real::from(u128::try_from(u_count - 1).expect("usize is representable as u128"));
            let v_denominator =
                Real::from(u128::try_from(v_count - 1).expect("usize is representable as u128"));
            let u_coordinates = (0..u_count)
                .map(|index| {
                    (Real::from(u128::try_from(index).expect("usize is representable as u128"))
                        / &u_denominator)
                        .map_err(|problem| GeometryError::Numeric(problem).into())
                })
                .collect::<Result<Vec<_>, BuildError>>()?;
            let v_coordinates = (0..v_count)
                .map(|index| {
                    (Real::from(u128::try_from(index).expect("usize is representable as u128"))
                        / &v_denominator)
                        .map_err(|problem| GeometryError::Numeric(problem).into())
                })
                .collect::<Result<Vec<_>, BuildError>>()?;
            affine_control_net_image(
                control_points,
                &u_coordinates,
                &v_coordinates,
                &Real::one(),
                &Real::one(),
                tensor_weights_are_constant(weights)?,
                tensor_weights_are_separable(weights)?,
            )
        }
        SurfaceExactData::Nurbs {
            u_degree,
            v_degree,
            control_points,
            weights,
            u_knots,
            v_knots,
        } => {
            let u_count = control_points[0].len();
            let v_count = control_points.len();
            let u_start = &u_knots[*u_degree];
            let u_end = &u_knots[u_count];
            let v_start = &v_knots[*v_degree];
            let v_end = &v_knots[v_count];
            let u_span = u_end - u_start;
            let v_span = v_end - v_start;
            let u_coordinates =
                normalized_greville_coordinates(u_count, *u_degree, u_knots, u_start, &u_span)?;
            let v_coordinates =
                normalized_greville_coordinates(v_count, *v_degree, v_knots, v_start, &v_span)?;
            affine_control_net_image(
                control_points,
                &u_coordinates,
                &v_coordinates,
                &u_span,
                &v_span,
                tensor_weights_are_constant(weights)?,
                tensor_weights_are_separable(weights)?,
            )
        }
        _ => Ok(None),
    }
}

/// Compare every weight to the first by strict value equality.
/// Reject missing first entries and propagate undecided comparisons.
pub(super) fn tensor_weights_are_constant(weights: &[Vec<Real>]) -> Result<bool, BuildError> {
    let Some(first) = weights.first().and_then(|row| row.first()) else {
        return Ok(false);
    };
    for weight in weights.iter().flatten().skip(1) {
        if !real_values_equal(weight, first)? {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Test a positive rectangular weight matrix for rank one using
/// cross products with the first row and column. Positivity makes
/// the first entry a valid pivot. Reject empty or ragged inputs.
pub(super) fn tensor_weights_are_separable(weights: &[Vec<Real>]) -> Result<bool, BuildError> {
    let Some(first_row) = weights.first() else {
        return Ok(false);
    };
    let Some(first) = first_row.first() else {
        return Ok(false);
    };
    if weights.iter().any(|row| row.len() != first_row.len()) {
        return Ok(false);
    }
    // These cross-products prove that the positive weight matrix has rank one
    // without choosing a potentially expression-expanding quotient.
    for row in weights.iter().skip(1) {
        for (weight, first_row_weight) in row.iter().zip(first_row) {
            if !real_values_equal(&(weight * first), &(&row[0] * first_row_weight))? {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// Average the next `degree` knots for each control and map from the
/// native knot domain to the unit interval. Requires a validated
/// positive degree, clamped knot vector and nonzero span. Numeric
/// failures propagate.
pub(super) fn normalized_greville_coordinates(
    count: usize,
    degree: usize,
    knots: &[Real],
    domain_start: &Real,
    domain_span: &Real,
) -> Result<Vec<Real>, BuildError> {
    let degree_scalar = Real::from(u128::try_from(degree).expect("usize is representable as u128"));
    (0..count)
        .map(|index| {
            let sum = knots[index + 1..=index + degree]
                .iter()
                .fold(Real::zero(), |sum, knot| sum + knot);
            let greville = (sum / &degree_scalar).map_err(GeometryError::Numeric)?;
            ((greville - domain_start) / domain_span)
                .map_err(|problem| GeometryError::Numeric(problem).into())
        })
        .collect()
}

/// Construct two independent axes from three corner controls and
/// check every control against its affine grid position. The validated
/// rectangular net and coordinate arrays must have matching dimensions.
/// Return `None` for a collapsed or mismatched grid and preserve the
/// separately proved weight facts on success.
pub(super) fn affine_control_net_image(
    control_points: &[Vec<Point3>],
    u_coordinates: &[Real],
    v_coordinates: &[Real],
    u_parameter_span: &Real,
    v_parameter_span: &Real,
    constant_weights: bool,
    separable_weights: bool,
) -> Result<Option<AffineTensorImage>, BuildError> {
    let origin = &control_points[0][0];
    let u = &control_points[0][control_points[0].len() - 1] - origin;
    let v = &control_points[control_points.len() - 1][0] - origin;
    let cross_squared = u.cross(&v).norm_squared();
    if decided_model_order(compare_reals(
        &cross_squared,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != std::cmp::Ordering::Greater
    {
        return Ok(None);
    }
    for (row, v_coordinate) in control_points.iter().zip(v_coordinates) {
        for (point, u_coordinate) in row.iter().zip(u_coordinates) {
            let expected = origin.clone() + u.clone() * u_coordinate + v.clone() * v_coordinate;
            if !points_equal(point, &expected)? {
                return Ok(None);
            }
        }
    }
    let spatial_area = cross_squared.sqrt().map_err(GeometryError::Numeric)?;
    Ok(Some(AffineTensorImage {
        spatial_area,
        parameter_area: u_parameter_span * v_parameter_span,
        constant_weights,
        separable_weights,
    }))
}

/// Divide each component by the same scalar. Return the first numeric
/// failure without substituting a direction for an undefined quotient.
pub(super) fn divide_vector_by_real(
    vector: Vector3,
    denominator: &Real,
) -> Result<Vector3, BuildError> {
    Ok(Vector3::from_xyz(
        (vector.0[0].clone() / denominator).map_err(GeometryError::Numeric)?,
        (vector.0[1].clone() / denominator).map_err(GeometryError::Numeric)?,
        (vector.0[2].clone() / denominator).map_err(GeometryError::Numeric)?,
    ))
}

/// Integrate section area relative to the nonzero initial normal.
/// Combine the two weighted Bézier axes in the doubled Bernstein degree.
/// A cross product equal to the normal times the squared denominator
/// gives constant scale one. For uniform weights, positive coefficients
/// of the determinant polynomial suffice and their mean is the integral.
///
/// The caller checks positive progress and holds axes fixed for nonaffine
/// height. Return `None` when the coefficient proof fails and propagate
/// numeric or comparison errors. The product has a quadratic number of terms
/// and binomial factors are computed separately for each term.
pub(super) fn certified_sweep_frame_area_integral(
    u_controls: &[Vector3],
    v_controls: &[Vector3],
    weights: &[Real],
    normal: &Vector3,
) -> Result<Option<Real>, BuildError> {
    if u_controls.len() != v_controls.len()
        || u_controls.len() != weights.len()
        || u_controls.is_empty()
    {
        return Ok(None);
    }
    for axis in u_controls.iter().chain(v_controls) {
        if !real_values_equal(&axis.dot(normal), &Real::zero())? {
            return Ok(None);
        }
    }
    let degree = u_controls.len() - 1;
    let Some(product_degree) = degree.checked_mul(2) else {
        return Ok(None);
    };
    let normal_squared = normal.norm_squared();
    let mut constant_area = true;
    let mut determinant_numerators = Vec::with_capacity(product_degree + 1);
    for product_index in 0..=product_degree {
        let first_min = product_index.saturating_sub(degree);
        let first_max = degree.min(product_index);
        let mut cross_coefficient = Vector3::zero();
        let mut weight_coefficient = Real::zero();
        for first in first_min..=first_max {
            let second = product_index - first;
            let coefficient = model_bernstein_product_coefficient(degree, first, second)?;
            let weighted_u = u_controls[first].clone() * &weights[first];
            let weighted_v = v_controls[second].clone() * &weights[second];
            cross_coefficient = cross_coefficient + weighted_u.cross(&weighted_v) * &coefficient;
            weight_coefficient += &coefficient * &weights[first] * &weights[second];
        }
        let expected = normal.clone() * weight_coefficient;
        constant_area &= vectors_equal(&cross_coefficient, &expected)?;
        let determinant_numerator =
            (cross_coefficient.dot(normal) / &normal_squared).map_err(GeometryError::Numeric)?;
        if !vectors_equal(
            &cross_coefficient,
            &(normal.clone() * &determinant_numerator),
        )? {
            return Ok(None);
        }
        determinant_numerators.push(determinant_numerator);
    }
    if constant_area {
        return Ok(Some(Real::one()));
    }
    for weight in &weights[1..] {
        if !real_values_equal(weight, &weights[0])? {
            return Ok(None);
        }
    }
    let weight_squared = &weights[0] * &weights[0];
    let mut integral = Real::zero();
    for numerator in determinant_numerators {
        let coefficient = (numerator / &weight_squared).map_err(GeometryError::Numeric)?;
        if decided_model_order(compare_reals(
            &coefficient,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != std::cmp::Ordering::Greater
        {
            return Ok(None);
        }
        integral += coefficient;
    }
    Ok(Some(
        (integral
            / Real::from(
                u128::try_from(product_degree + 1).expect("usize is representable as u128"),
            ))
        .map_err(GeometryError::Numeric)?,
    ))
}

/// Weight a product of two degree-d basis functions at indices i and j
/// by `C(d,i) C(d,j) / C(2d,i+j)`. Indices must be at most d. Reject
/// overflow of the product degree and propagate numeric errors.
pub(super) fn model_bernstein_product_coefficient(
    degree: usize,
    first: usize,
    second: usize,
) -> Result<Real, BuildError> {
    let product_degree = degree
        .checked_mul(2)
        .ok_or(GeometryError::Numeric(hyperreal::Problem::OutOfRange))?;
    let numerator = model_binomial_real(degree, first)? * model_binomial_real(degree, second)?;
    (numerator / model_binomial_real(product_degree, first + second)?)
        .map_err(|problem| GeometryError::Numeric(problem).into())
}

/// Compute n choose k through exact ratios using the shorter symmetric
/// index. Callers supply `k <= n` with `n + 1` representable.
pub(super) fn model_binomial_real(n: usize, k: usize) -> Result<Real, BuildError> {
    let k = k.min(n - k);
    let mut result = Real::one();
    for index in 1..=k {
        result = (result
            * Real::from(u128::try_from(n + 1 - index).expect("usize is representable as u128"))
            / Real::from(u128::try_from(index).expect("usize is representable as u128")))
        .map_err(GeometryError::Numeric)?;
    }
    Ok(result)
}

/// Encode direction controls as points with the shared sweep weights.
/// The resulting Bézier curve evaluates a vector relative to zero.
/// Reject invalid control counts and weights through the curve constructor.
pub(super) fn vector_control_curve(
    controls: Vec<Vector3>,
    weights: &[Real],
) -> Result<Curve3, GeometryError> {
    Curve3::rational_bezier(
        controls.into_iter().map(Point3::from).collect(),
        weights.to_vec(),
    )
}

/// Repeat a fixed direction once per path weight to represent a constant
/// axis in the same rational basis and propagate construction errors.
pub(super) fn constant_vector_curve(
    vector: &Vector3,
    weights: &[Real],
) -> Result<Curve3, GeometryError> {
    vector_control_curve(vec![vector.clone(); weights.len()], weights)
}

/// Apply only the linear part of a spatial transform to each axis
/// control, keeping the rational weights. Reject other curve families
/// because their direction transport is unspecified here.
pub(super) fn transform_vector_curve(
    curve: &Curve3,
    transform: &Matrix4,
) -> Result<Curve3, GeometryError> {
    let Curve3ExactData::RationalBezier {
        control_points,
        weights,
    } = curve.exact_data()
    else {
        return Err(GeometryError::UnsupportedTransform);
    };
    Curve3::rational_bezier(
        control_points
            .into_iter()
            .map(|point| Point3::from(transform.transform_direction3(&Vector3::from(point))))
            .collect(),
        weights,
    )
}

/// Check a two-column wall against translations of one positive-weight
/// path by the two endpoint offsets. Allow either path traversal, column
/// order and one common weight multiplier. Propagate undecided equalities.
pub(super) fn translated_rational_bezier_surface_equal(
    actual_points: &[Vec<Point3>],
    actual_weights: &[Vec<Real>],
    path_points: &[Point3],
    path_weights: &[Real],
    start_offset: &Vector3,
    end_offset: &Vector3,
) -> Result<bool, BuildError> {
    if actual_points.len() != path_points.len()
        || actual_weights.len() != path_weights.len()
        || path_points.is_empty()
        || actual_points.iter().any(|row| row.len() != 2)
        || actual_weights.iter().any(|row| row.len() != 2)
    {
        return Ok(false);
    }
    for reverse_path in [false, true] {
        for swap_profile in [false, true] {
            let path_index = |row: usize| {
                if reverse_path {
                    path_points.len() - 1 - row
                } else {
                    row
                }
            };
            let first_path_index = path_index(0);
            let weight_scale = (&actual_weights[0][0] / &path_weights[first_path_index])
                .map_err(GeometryError::Numeric)?;
            let mut equal = true;
            for row in 0..path_points.len() {
                let expected_row = path_index(row);
                for column in 0..2 {
                    let expected_column = if swap_profile { 1 - column } else { column };
                    let offset = if expected_column == 0 {
                        start_offset
                    } else {
                        end_offset
                    };
                    if !points_equal(
                        &actual_points[row][column],
                        &(path_points[expected_row].clone() + offset),
                    )? || !real_values_equal(
                        &actual_weights[row][column],
                        &(&path_weights[expected_row] * &weight_scale),
                    )? {
                        equal = false;
                        break;
                    }
                }
                if !equal {
                    break;
                }
            }
            if equal {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// Borrow the aligned trajectory and direction controls for one wall check.
#[derive(Clone, Copy)]
pub(super) struct RationalBezierSweepControlView<'a> {
    /// Origin trajectory in spatial coordinates.
    pub(super) path_points: &'a [Point3],
    /// Positive denominator controls shared by all three paths.
    pub(super) path_weights: &'a [Real],
    /// Controls multiplying the first section coordinate.
    pub(super) u_controls: &'a [Vector3],
    /// Controls multiplying the second section coordinate.
    pub(super) v_controls: &'a [Vector3],
}

/// Construct each expected wall control by applying the moving frame
/// to one endpoint of the profile edge. Try both path and edge directions
/// and compare weights up to a common scale. Incompatible nets return
/// false. Unresolved point or scalar comparisons propagate.
pub(super) fn framed_rational_bezier_surface_equal(
    actual_points: &[Vec<Point3>],
    actual_weights: &[Vec<Real>],
    frame: RationalBezierSweepControlView<'_>,
    start: &CurvePoint2,
    end: &CurvePoint2,
) -> Result<bool, BuildError> {
    let RationalBezierSweepControlView {
        path_points,
        path_weights,
        u_controls,
        v_controls,
    } = frame;
    if actual_points.len() != path_points.len()
        || actual_weights.len() != path_weights.len()
        || u_controls.len() != path_points.len()
        || v_controls.len() != path_points.len()
        || path_points.is_empty()
        || actual_points.iter().any(|row| row.len() != 2)
        || actual_weights.iter().any(|row| row.len() != 2)
    {
        return Ok(false);
    }
    for reverse_path in [false, true] {
        for swap_profile in [false, true] {
            let path_index = |row: usize| {
                if reverse_path {
                    path_points.len() - 1 - row
                } else {
                    row
                }
            };
            let first_path_index = path_index(0);
            let weight_scale = (&actual_weights[0][0] / &path_weights[first_path_index])
                .map_err(GeometryError::Numeric)?;
            let mut equal = true;
            for row in 0..path_points.len() {
                let expected_row = path_index(row);
                for column in 0..2 {
                    let coordinate = if (column == 0) ^ swap_profile {
                        start
                    } else {
                        end
                    };
                    let expected = path_points[expected_row].clone()
                        + u_controls[expected_row].clone() * coordinate.x()
                        + v_controls[expected_row].clone() * coordinate.y();
                    if !points_equal(&actual_points[row][column], &expected)?
                        || !real_values_equal(
                            &actual_weights[row][column],
                            &(&path_weights[expected_row] * &weight_scale),
                        )?
                    {
                        equal = false;
                        break;
                    }
                }
                if !equal {
                    break;
                }
            }
            if equal {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// Project to coordinates of a previously verified plane, allowing
/// nonorthogonal axes. Pass Gram-system division errors to the builder.
pub(super) fn project_point_to_surface_plane(
    point: &Point3,
    surface: &Surface,
) -> Result<CurvePoint2, BuildError> {
    let origin = surface
        .plane_origin()
        .expect("planar certificate prevalidates plane surfaces");
    let (u, v) = surface
        .plane_directions()
        .expect("planar certificate prevalidates plane surfaces");
    project_point_to_plane_frame(point, origin, u, v)
}

/// Return the signed plane equation at the point using the unnormalized
/// chart normal. Requires a known plane. The sign follows the chart axes
/// before applying face orientation.
pub(super) fn planar_surface_value(surface: &Surface, point: &Point3) -> Real {
    let origin = surface
        .plane_origin()
        .expect("planar certificate prevalidates plane surfaces");
    let (u, v) = surface
        .plane_directions()
        .expect("planar certificate prevalidates plane surfaces");
    u.cross(v).dot(&(point - origin))
}

/// Project onto the line through `point` with the given nonzero direction.
/// Divide by squared length to get its parameter even for a nonunit axis.
/// Collinearity needs a separate proof.
pub(super) fn line_parameter(
    candidate: &Point3,
    point: &Point3,
    direction: &Vector3,
) -> Result<Real, BuildError> {
    ((candidate - point).dot(direction) / direction.norm_squared())
        .map_err(GeometryError::Numeric)
        .map_err(BuildError::from)
}

/// Select the smaller value strictly, retaining the first representative
/// on equality and returning an error for an undecided order.
pub(super) fn minimum_real(first: &Real, second: &Real) -> Result<Real, BuildError> {
    Ok(
        if decided_model_order(compare_reals(first, second, crate::STRICT_PREDICATES))?
            == std::cmp::Ordering::Greater
        {
            second.clone()
        } else {
            first.clone()
        },
    )
}

/// Select the greater value strictly, retaining the first representative
/// on equality and returning an error for an undecided order.
pub(super) fn maximum_real(first: &Real, second: &Real) -> Result<Real, BuildError> {
    Ok(
        if decided_model_order(compare_reals(first, second, crate::STRICT_PREDICATES))?
            == std::cmp::Ordering::Less
        {
            second.clone()
        } else {
            first.clone()
        },
    )
}

/// Test membership in any closed material interval or isolated contact
/// on a line. Stop at the first hit and propagate undecided comparisons.
pub(super) fn parameter_in_line_material(
    parameter: &Real,
    intervals: &[(Real, Real)],
    contacts: &[Real],
) -> Result<bool, BuildError> {
    for interval in intervals {
        if decided_model_order(compare_reals(
            parameter,
            &interval.0,
            crate::STRICT_PREDICATES,
        ))? != std::cmp::Ordering::Less
            && decided_model_order(compare_reals(
                parameter,
                &interval.1,
                crate::STRICT_PREDICATES,
            ))? != std::cmp::Ordering::Greater
        {
            return Ok(true);
        }
    }
    for contact in contacts {
        if decided_model_order(compare_reals(parameter, contact, crate::STRICT_PREDICATES))?
            == std::cmp::Ordering::Equal
        {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Check all three components, using known zero differences before
/// strict scalar comparisons. Keep a failed comparison distinct from
/// a proved mismatch.
pub(super) fn vectors_equal(left: &Vector3, right: &Vector3) -> Result<bool, BuildError> {
    for axis in 0..3 {
        if (&left.0[axis] - &right.0[axis]).zero_status() == hyperreal::ZeroKnowledge::Zero {
            continue;
        }
        match compare_reals(&left.0[axis], &right.0[axis], crate::STRICT_PREDICATES) {
            PredicateOutcome::Decided {
                value: std::cmp::Ordering::Equal,
                ..
            } => {}
            PredicateOutcome::Decided { .. } => return Ok(false),
            PredicateOutcome::Unknown { needed, stage } => {
                return Err(BuildError::Geometry(GeometryError::PredicateUnresolved {
                    needed,
                    stage,
                }));
            }
        }
    }
    Ok(true)
}

/// Borrow x, y or z by its zero-based spatial axis. Callers must bound
/// the index to the three coordinates.
pub(super) fn point3_component(point: &Point3, axis: usize) -> &Real {
    match axis {
        0 => &point.x,
        1 => &point.y,
        2 => &point.z,
        _ => unreachable!("three-dimensional component index"),
    }
}

/// Require a strict spatial point comparison and preserve the predicate
/// stage and refinement need when equality remains unresolved.
pub(super) fn points_equal(left: &Point3, right: &Point3) -> Result<bool, BuildError> {
    match point3_equal(left, right, crate::STRICT_PREDICATES) {
        PredicateOutcome::Decided { value, .. } => Ok(value),
        PredicateOutcome::Unknown { needed, stage } => {
            Err(BuildError::Geometry(GeometryError::PredicateUnresolved {
                needed,
                stage,
            }))
        }
    }
}

/// Compare both represented chart coordinates strictly, starting with
/// x and returning early on a mismatch or unresolved comparison.
pub(super) fn curve_points_equal(
    left: &CurvePoint2,
    right: &CurvePoint2,
) -> Result<bool, BuildError> {
    Ok(real_values_equal(left.x(), right.x())? && real_values_equal(left.y(), right.y())?)
}

/// Lift the expected affine controls and weights to homogeneous form.
/// Reject unmatched counts and require one projective scale for the net.
pub(super) fn validate_rational_pcurve_controls(
    actual: &RationalBezier2,
    expected_points: &[CurvePoint2],
    expected_weights: &[Real],
) -> Result<(), BuildError> {
    if expected_points.len() != expected_weights.len() {
        return Err(BuildError::EdgeUseSupportMismatch);
    }
    let expected: Vec<_> = expected_points
        .iter()
        .zip(expected_weights)
        .map(|(point, weight)| hypercurve::HomogeneousControl2::from_affine(point, weight.clone()))
        .collect();
    validate_homogeneous_pcurve_controls(actual.homogeneous_controls(), &expected)
}

/// Find a nonzero coefficient in the actual net, require a corresponding
/// nonzero coefficient, and compare all coordinates by cross multiplication.
/// This allows zero or infinite leading controls. Empty or all-zero nets
/// and inconsistent ratios fail the edge image check.
pub(super) fn validate_homogeneous_pcurve_controls(
    actual: &[hypercurve::HomogeneousControl2],
    expected: &[hypercurve::HomogeneousControl2],
) -> Result<(), BuildError> {
    if actual.len() != expected.len() || actual.is_empty() {
        return Err(BuildError::EdgeUseSupportMismatch);
    }
    // Unclamped NURBS may begin with an infinite or zero control. Choose a
    // nonzero coefficient of the full net, without requiring affine projection.
    let mut gauge = None;
    'controls: for (a, b) in actual.iter().zip(expected) {
        for (a, b) in [(a.weight(), b.weight()), (a.x(), b.x()), (a.y(), b.y())] {
            if !real_values_equal(a, &Real::zero())? {
                if real_values_equal(b, &Real::zero())? {
                    return Err(BuildError::EdgeUseSupportMismatch);
                }
                gauge = Some((a, b));
                break 'controls;
            }
        }
    }
    let (actual_weight, expected_weight) = gauge.ok_or(BuildError::EdgeUseSupportMismatch)?;
    for (a, b) in actual.iter().zip(expected) {
        for (a, b) in [(a.x(), b.x()), (a.y(), b.y()), (a.weight(), b.weight())] {
            if !real_values_equal(&(a * expected_weight), &(b * actual_weight))? {
                return Err(BuildError::EdgeUseSupportMismatch);
            }
        }
    }
    Ok(())
}

/// Retain the original segment as a native line or circular arc when
/// building a general path for selected-point classification.
pub(super) fn curve2_from_segment(segment: Segment2) -> Curve2 {
    match segment {
        Segment2::Line(line) => Curve2::from(line),
        Segment2::Arc(arc) => Curve2::from(arc),
    }
}

/// Reconstruct the projected profile from validated positive weights.
/// Use quadratic or cubic polynomial storage for matching uniform nets,
/// a rational quadratic for three nonuniform controls and the general
/// rational constructor otherwise. Reject short or unmatched arrays.
pub(super) fn planar_rational_bezier_curve(
    control_points: Vec<CurvePoint2>,
    weights: Vec<Real>,
) -> Result<Curve2, BuildError> {
    if control_points.len() != weights.len() || control_points.len() < 2 {
        return Err(GeometryError::PlanarCurveConstruction(
            hypercurve::CurveError::InvalidRationalBezier,
        )
        .into());
    }
    let uniform = weights.iter().all(|weight| weight == &weights[0]);
    match (uniform, control_points.as_slice(), weights.as_slice()) {
        (true, [start, control, end], _) => Ok(Curve2::from(QuadraticBezier2::new(
            start.clone(),
            control.clone(),
            end.clone(),
        ))),
        (true, [start, first, second, end], _) => Ok(Curve2::from(CubicBezier2::new(
            start.clone(),
            first.clone(),
            second.clone(),
            end.clone(),
        ))),
        (false, [start, control, end], [start_weight, control_weight, end_weight]) => {
            Ok(Curve2::from(
                RationalQuadraticBezier2::try_new(
                    start.clone(),
                    control.clone(),
                    end.clone(),
                    start_weight.clone(),
                    control_weight.clone(),
                    end_weight.clone(),
                )
                .map_err(GeometryError::from)?,
            ))
        }
        _ => Ok(Curve2::from(
            RationalBezier2::try_new(control_points, weights).map_err(GeometryError::from)?,
        )),
    }
}

/// Map a rational Bézier pcurve into the unit chart of a bilinear
/// NURBS span. Translate homogeneous coordinates by the weighted lower
/// bounds and scale by each span. A different family or an undecided
/// reconstruction fails the support check. Numeric errors propagate.
pub(super) fn normalize_single_span_nurbs_pcurve(
    curve: &Curve2,
    u_start: &Real,
    u_end: &Real,
    v_start: &Real,
    v_end: &Real,
) -> Result<Curve2, BuildError> {
    let Some(CurveGeometry2::RationalBezier(curve)) = curve.geometry() else {
        return Err(BuildError::EdgeUseSupportMismatch);
    };
    let u_span = u_end - u_start;
    let v_span = v_end - v_start;
    let controls = curve
        .homogeneous_controls()
        .iter()
        .map(|point| {
            Ok(hypercurve::HomogeneousControl2::new(
                ((point.x() - u_start * point.weight()) / &u_span)
                    .map_err(GeometryError::Numeric)?,
                ((point.y() - v_start * point.weight()) / &v_span)
                    .map_err(GeometryError::Numeric)?,
                point.weight().clone(),
            ))
        })
        .collect::<Result<Vec<_>, BuildError>>()?;
    let Classification::Decided(curve) =
        crate::error::classified(RationalBezier2::from_homogeneous_controls(controls))
            .map_err(GeometryError::from)?
    else {
        return Err(BuildError::EdgeUseSupportMismatch);
    };
    Ok(Curve2::from(curve))
}

/// Check rational Bézier or NURBS control nets up to one nonzero scale.
/// Splines must agree in degree and native knots. A family mismatch or
/// different net fails this particular correspondence proof.
pub(super) fn validate_projective_pcurve_equal(
    actual: &Curve2,
    expected: &Curve2,
) -> Result<(), BuildError> {
    match (actual.geometry(), expected.geometry()) {
        (
            Some(CurveGeometry2::RationalBezier(actual)),
            Some(CurveGeometry2::RationalBezier(expected)),
        ) => validate_homogeneous_pcurve_controls(
            actual.homogeneous_controls(),
            expected.homogeneous_controls(),
        ),
        (Some(CurveGeometry2::Nurbs(actual)), Some(CurveGeometry2::Nurbs(expected))) => {
            if actual.degree() != expected.degree()
                || !real_slices_equal(actual.knots(), expected.knots())?
            {
                return Err(BuildError::EdgeUseSupportMismatch);
            }
            validate_homogeneous_pcurve_controls(
                actual.homogeneous_controls(),
                expected.homogeneous_controls(),
            )
        }
        _ => Err(BuildError::EdgeUseSupportMismatch),
    }
}

/// Require matching lengths and pairwise strict equality in source
/// order. Stop at the first difference or unresolved comparison.
pub(super) fn real_slices_equal(left: &[Real], right: &[Real]) -> Result<bool, BuildError> {
    if left.len() != right.len() {
        return Ok(false);
    }
    for (left, right) in left.iter().zip(right) {
        if !real_values_equal(left, right)? {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Paired row-major grids of spatial controls and projective weights.
type TensorControlNet = (Vec<Vec<Point3>>, Vec<Vec<Real>>);

/// Candidate translated Bézier net with its original profile interval.
pub(super) struct TrimmedRationalTensorProfile {
    /// Restricted first column paired with its translation.
    pub(super) points: Vec<Vec<Point3>>,
    /// Weight shared by each pair of ruling endpoints.
    pub(super) weights: Vec<Vec<Real>>,
    /// Lower parameter retained before restriction to a local unit chart.
    pub(super) start: Real,
    /// Upper parameter in the source profile chart.
    pub(super) end: Real,
}

/// Candidate translated NURBS net retaining the trimmed knot chart.
pub(super) struct TrimmedNurbsTensorProfile {
    /// Restricted profile and its translated controls by row.
    pub(super) points: Vec<Vec<Point3>>,
    /// Matching positive weights on both columns.
    pub(super) weights: Vec<Vec<Real>>,
    /// Knot vector after restricting the original profile.
    pub(super) knots: Vec<Real>,
}

/// Pair each spatial profile control with its translate to construct
/// candidate straight rulings for the tensor graph proof.
pub(super) fn translation_tensor_rows(
    control_points: &[Point3],
    direction: &Vector3,
) -> Vec<Vec<Point3>> {
    control_points
        .iter()
        .map(|point| vec![point.clone(), point.clone() + direction])
        .collect()
}

/// Assign both endpoints of each translated ruling the same weight
/// so interpolation across it remains affine.
pub(super) fn duplicated_tensor_weights(weights: &[Real]) -> Vec<Vec<Real>> {
    weights
        .iter()
        .map(|weight| vec![weight.clone(), weight.clone()])
        .collect()
}

/// Put the two ruling endpoints in adjacent columns. Transpose controls
/// and weights together, declining empty or mismatched two-row data.
pub(super) fn transpose_two_row_tensor(
    points: &[Vec<Point3>],
    weights: &[Vec<Real>],
) -> Option<TensorControlNet> {
    if points.len() != 2
        || weights.len() != 2
        || points[0].is_empty()
        || points[0].len() != points[1].len()
        || weights[0].len() != points[0].len()
        || weights[1].len() != points[0].len()
    {
        return None;
    }
    let mut transposed_points = Vec::with_capacity(points[0].len());
    let mut transposed_weights = Vec::with_capacity(points[0].len());
    for index in 0..points[0].len() {
        transposed_points.push(vec![points[0][index].clone(), points[1][index].clone()]);
        transposed_weights.push(vec![weights[0][index].clone(), weights[1][index].clone()]);
    }
    Some((transposed_points, transposed_weights))
}

/// Build the rational graph of an affine profile parameter and a
/// weighted displacement. Elevate the denominator and displacement by
/// one degree to match the product of parameter and denominator.
/// Return chart coordinates in the requested axis order. Require at
/// least two matched controls and propagate invalid divisions.
pub(super) fn rational_tensor_graph_controls(
    weights: &[Real],
    coefficients: &[Real],
    parameter_start: &Real,
    parameter_span: &Real,
    profile_axis: SurfaceIsoAxis,
) -> Result<(Vec<CurvePoint2>, Vec<Real>), BuildError> {
    if weights.len() < 2 || weights.len() != coefficients.len() {
        return Err(BuildError::EdgeUseSupportMismatch);
    }
    let control_count = weights.len();
    let denominator =
        Real::from(u128::try_from(control_count).map_err(|_| GeometryError::InvalidDegree)?);
    let coefficient_homogeneous = weights
        .iter()
        .zip(coefficients)
        .map(|(weight, coefficient)| weight * coefficient)
        .collect::<Vec<_>>();
    let mut elevated_points = Vec::with_capacity(control_count + 1);
    let mut elevated_weights = Vec::with_capacity(control_count + 1);
    for index in 0..=control_count {
        let alpha = (Real::from(u128::try_from(index).map_err(|_| GeometryError::InvalidDegree)?)
            / &denominator)
            .map_err(GeometryError::Numeric)?;
        let one_minus_alpha = Real::one() - &alpha;
        let previous_weight = (index > 0).then(|| weights[index - 1].clone());
        let next_weight = (index < control_count).then(|| weights[index].clone());
        let elevated_weight = previous_weight
            .as_ref()
            .map_or_else(Real::zero, |weight| &alpha * weight)
            + next_weight
                .as_ref()
                .map_or_else(Real::zero, |weight| &one_minus_alpha * weight);
        let local_parameter_homogeneous = previous_weight
            .as_ref()
            .map_or_else(Real::zero, |weight| &alpha * weight);
        let parameter_homogeneous =
            parameter_start * &elevated_weight + parameter_span * local_parameter_homogeneous;
        let previous_coefficient = if index > 0 {
            &alpha * &coefficient_homogeneous[index - 1]
        } else {
            Real::zero()
        };
        let next_coefficient = if index < control_count {
            &one_minus_alpha * &coefficient_homogeneous[index]
        } else {
            Real::zero()
        };
        let coefficient = ((previous_coefficient + next_coefficient) / &elevated_weight)
            .map_err(GeometryError::Numeric)?;
        let parameter =
            (parameter_homogeneous / &elevated_weight).map_err(GeometryError::Numeric)?;
        elevated_points.push(match profile_axis {
            SurfaceIsoAxis::U => CurvePoint2::new(parameter, coefficient),
            SurfaceIsoAxis::V => CurvePoint2::new(coefficient, parameter),
        });
        elevated_weights.push(elevated_weight);
    }
    Ok((elevated_points, elevated_weights))
}

/// Unwrap the geometry failure from helpers whose only fallible steps
/// are numeric or geometric. A topology failure violates this precondition.
pub(super) fn build_error_geometry(error: BuildError) -> GeometryError {
    match error {
        BuildError::Geometry(error) => error,
        _ => unreachable!("exact scalar comparison only returns geometry errors"),
    }
}

/// Compare oriented control nets and weights up to a common scale.
/// NURBS also require equal degree and knots. For a native line,
/// require an affine parameterization of the selected spline interval
/// with the same directed endpoints. Collinearity alone would allow
/// different points at corresponding parameters.
pub(super) fn tensor_curve_images_equal(
    actual: &Curve3,
    expected: &Curve3,
) -> Result<bool, BuildError> {
    if let Curve3ExactData::Line(line) = actual.exact_data() {
        let (points, weights, degree) = match expected.exact_data() {
            Curve3ExactData::RationalBezier {
                control_points,
                weights,
            } => (control_points, weights, 1),
            Curve3ExactData::Nurbs {
                degree,
                control_points,
                weights,
                ..
            } => (control_points, weights, degree),
            _ => return Ok(false),
        };
        if degree != 1 || points.len() != 2 || weights.len() != 2 {
            // Check endpoints before constructing a line. A collapsed
            // iso-curve cannot match the nondegenerate spatial edge.
            return Ok(points_equal(&line.start, &points[0])?
                && points_equal(&line.end, &points[points.len() - 1])?
                && expected.canonical_line()?.is_some());
        }
        return Ok(real_values_equal(&weights[0], &weights[1])?
            && points_equal(&line.start, &points[0])?
            && points_equal(&line.end, &points[1])?);
    }
    let unpack = |curve: &Curve3| match curve.exact_data() {
        Curve3ExactData::RationalBezier {
            control_points,
            weights,
        } => Some((control_points, weights, None, None)),
        Curve3ExactData::Nurbs {
            degree,
            control_points,
            weights,
            knots,
        } => Some((control_points, weights, Some(degree), Some(knots))),
        _ => None,
    };
    let Some((actual_points, actual_weights, actual_degree, actual_knots)) = unpack(actual) else {
        return Ok(false);
    };
    let Some((expected_points, expected_weights, expected_degree, expected_knots)) =
        unpack(expected)
    else {
        return Ok(false);
    };
    if actual_degree != expected_degree
        || actual_points.len() != expected_points.len()
        || actual_weights.len() != expected_weights.len()
    {
        return Ok(false);
    }
    match (actual_knots.as_ref(), expected_knots.as_ref()) {
        (Some(actual), Some(expected)) if actual.len() == expected.len() => {
            for (actual, expected) in actual.iter().zip(expected) {
                if !real_values_equal(actual, expected)? {
                    return Ok(false);
                }
            }
        }
        (None, None) => {}
        _ => return Ok(false),
    }
    for (actual, expected) in actual_points.iter().zip(&expected_points) {
        if !points_equal(actual, expected)? {
            return Ok(false);
        }
    }
    let weight_scale =
        (&actual_weights[0] / &expected_weights[0]).map_err(GeometryError::Numeric)?;
    for (actual, expected) in actual_weights.iter().zip(&expected_weights) {
        if !real_values_equal(actual, &(expected * &weight_scale))? {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Require the same family and domain, then compare each defining
/// map, including retained origins and inner sources. Opposite rotation
/// axes require opposite angles. Different representations can fail this
/// test even for equal images. Propagate unresolved comparisons.
pub(super) fn curve_parameterizations_equal(
    actual: &Curve3,
    expected: &Curve3,
) -> Result<bool, BuildError> {
    if actual.kind() != expected.kind()
        || actual.domain().start().compare(expected.domain().start())? != std::cmp::Ordering::Equal
        || actual.domain().end().compare(expected.domain().end())? != std::cmp::Ordering::Equal
    {
        return Ok(false);
    }
    match (actual.exact_data(), expected.exact_data()) {
        (Curve3ExactData::AffineImage(actual), Curve3ExactData::AffineImage(expected)) => {
            for (left, right) in actual
                .transform
                .0
                .iter()
                .flatten()
                .zip(expected.transform.0.iter().flatten())
            {
                if !real_values_equal(left, right)? {
                    return Ok(false);
                }
            }
            curve_parameterizations_equal(&actual.source, &expected.source)
        }
        (Curve3ExactData::Rotation(actual), Curve3ExactData::Rotation(expected)) => {
            if !actual.origin.coincides_with(&expected.origin)?
                || !points_equal(&actual.axis_origin, &expected.axis_origin)?
            {
                return Ok(false);
            }
            if vectors_equal(&actual.axis, &expected.axis)? {
                Ok(actual.angle_direction == expected.angle_direction
                    && real_values_equal(&actual.angle_offset, &expected.angle_offset)?)
            } else if vectors_equal(&actual.axis, &(-expected.axis.clone()))? {
                Ok(actual.angle_direction == -expected.angle_direction
                    && real_values_equal(&actual.angle_offset, &(-expected.angle_offset.clone()))?)
            } else {
                Ok(false)
            }
        }
        (Curve3ExactData::Translation(actual), Curve3ExactData::Translation(expected)) => {
            Ok(actual.origin.coincides_with(&expected.origin)?
                && vectors_equal(&actual.displacement, &expected.displacement)?)
        }
        (Curve3ExactData::PlanarImage(actual), Curve3ExactData::PlanarImage(expected)) => actual
            .parameterization_equals(&expected)
            .map_err(Into::into),
        (Curve3ExactData::TensorImage(actual), Curve3ExactData::TensorImage(expected)) => actual
            .parameterization_equals(&expected)
            .map_err(Into::into),
        (Curve3ExactData::Line(actual), Curve3ExactData::Line(expected)) => {
            Ok(points_equal(&actual.start, &expected.start)?
                && points_equal(&actual.end, &expected.end)?)
        }
        (
            Curve3ExactData::RationalBezier { .. } | Curve3ExactData::Nurbs { .. },
            Curve3ExactData::RationalBezier { .. } | Curve3ExactData::Nurbs { .. },
        ) => tensor_curve_images_equal(actual, expected),
        (Curve3ExactData::EllipseArc(actual), Curve3ExactData::EllipseArc(expected)) => {
            Ok(actual.circle == expected.circle
                && actual.direction == expected.direction
                && points_equal(&actual.center, &expected.center)?
                && vectors_equal(&actual.x, &expected.x)?
                && vectors_equal(&actual.y, &expected.y)?
                && real_values_equal(&actual.x_radius, &expected.x_radius)?
                && real_values_equal(&actual.y_radius, &expected.y_radius)?
                && real_values_equal(&actual.angle_at_start, &expected.angle_at_start)?)
        }
        _ => Ok(false),
    }
}

/// Require two native circular arcs and compare their complete timed
/// maps, allowing phase and frame changes that preserve traversal.
pub(super) fn circle_parameterizations_equal(
    actual: &Curve3,
    expected: &Curve3,
) -> Result<bool, BuildError> {
    let Curve3ExactData::EllipseArc(actual) = actual.exact_data() else {
        return Ok(false);
    };
    let Curve3ExactData::EllipseArc(expected) = expected.exact_data() else {
        return Ok(false);
    };
    circle_data_parameterizations_equal(&actual, &expected)
}

/// Compare circle domains, centers and radii before checking the
/// oriented frame. Equal authored axes, phase and direction suffice.
/// Otherwise compare radial and signed tangent directions at the common
/// start. Retry an unresolved anchored comparison using phase at zero.
pub(crate) fn circle_data_parameterizations_equal(
    actual: &EllipseArcExactData,
    expected: &EllipseArcExactData,
) -> Result<bool, BuildError> {
    if !actual.circle
        || !expected.circle
        || !real_values_equal(&actual.domain_start, &expected.domain_start)?
        || !real_values_equal(&actual.domain_end, &expected.domain_end)?
        || !points_equal(&actual.center, &expected.center)?
        || !real_values_equal(&actual.x_radius, &expected.x_radius)?
        || !real_values_equal(&actual.y_radius, &expected.y_radius)?
    {
        return Ok(false);
    }

    // Equal authored frames, phase and direction prove the whole map before
    // any trig expansion. A split can retain two algebraically equal phase
    // expressions whose separately expanded sine/cosine forms are undecided.
    // This is only a positive proof; unavailable frame/phase equality falls
    // through to the existing rotated-frame certificates.
    if actual.direction == expected.direction
        && matches!(vectors_equal(&actual.x, &expected.x), Ok(true))
        && matches!(vectors_equal(&actual.y, &expected.y), Ok(true))
        && compare_reals(
            &actual.angle_at_start,
            &expected.angle_at_start,
            crate::STRICT_PREDICATES,
        )
        .value()
            == Some(std::cmp::Ordering::Equal)
    {
        return Ok(true);
    }

    // The common domain start is an exact anchor. Its radial vector and signed
    // unit angular tangent determine the complete parameterization. Anchoring
    // avoids constructing doubled inverse-angle phases for reversed STEP arcs.
    // Keep the earlier direct-domain form as an alternate exact proof: changing
    // the comparison frame must not discard a previously available certificate.
    let frame = |arc: &EllipseArcExactData, anchored: bool| {
        let phase = if anchored {
            arc.angle_at_start.clone()
        } else if arc.direction > 0 {
            &arc.angle_at_start - &arc.domain_start
        } else {
            &arc.angle_at_start + &arc.domain_start
        };
        let sine = phase.clone().sin();
        let cosine = phase.cos();
        let x = arc.x.clone() * &cosine + arc.y.clone() * &sine;
        let y = if arc.direction > 0 {
            -arc.x.clone() * sine + arc.y.clone() * cosine
        } else {
            arc.x.clone() * sine - arc.y.clone() * cosine
        };
        (x, y)
    };
    let compare = |anchored| {
        let (actual_x, actual_y) = frame(actual, anchored);
        let (expected_x, expected_y) = frame(expected, anchored);
        Ok(vectors_equal(&actual_x, &expected_x)? && vectors_equal(&actual_y, &expected_y)?)
    };
    match compare(true) {
        Err(BuildError::Geometry(GeometryError::PredicateUnresolved { .. })) => compare(false),
        result => result,
    }
}

/// Accept equality only from a decided strict scalar comparison.
/// Return the requested refinement and escalation stage on failure.
pub(super) fn real_values_equal(left: &Real, right: &Real) -> Result<bool, BuildError> {
    match compare_reals(left, right, crate::STRICT_PREDICATES) {
        PredicateOutcome::Decided { value, .. } => Ok(value == std::cmp::Ordering::Equal),
        PredicateOutcome::Unknown { needed, stage } => {
            Err(BuildError::Geometry(GeometryError::PredicateUnresolved {
                needed,
                stage,
            }))
        }
    }
}

/// Insert a represented or selected cut into increasing parameter order,
/// discarding a proved duplicate. A failed comparison leaves the list intact.
pub(super) fn insert_exact_split_parameter(
    parameters: &mut Vec<Parameter>,
    candidate: Parameter,
) -> Result<(), GeometryError> {
    let mut insertion = parameters.len();
    for (index, parameter) in parameters.iter().enumerate() {
        match candidate.compare(parameter)? {
            std::cmp::Ordering::Less => {
                insertion = index;
                break;
            }
            std::cmp::Ordering::Equal => return Ok(()),
            std::cmp::Ordering::Greater => {}
        }
    }
    parameters.insert(insertion, candidate);
    Ok(())
}

/// Carry coordinate and angular laws through an edge split. Recompute
/// an affine law from scalar endpoints after local reparameterization.
/// For retained endpoints require the original law to map both ends
/// in traversal order or fail with an unrepresentable parameter.
pub(super) fn split_parameter_correspondence(
    source: &ParameterCorrespondence,
    pcurve: &Pcurve,
    edge_domain: &ParameterRange,
    direction: Direction,
) -> Result<ParameterCorrespondence, BuildError> {
    match source {
        ParameterCorrespondence::Coordinate { .. } => Ok(source.clone()),
        ParameterCorrespondence::AngularSweep => Ok(ParameterCorrespondence::AngularSweep),
        ParameterCorrespondence::Affine { scale, offset } => {
            let (edge_start, edge_end) = match direction {
                Direction::Forward => (edge_domain.start(), edge_domain.end()),
                Direction::Reversed => (edge_domain.end(), edge_domain.start()),
            };
            let (local_start, local_end) = pcurve.curve().parameter_endpoints();
            if let (Some(edge_start), Some(edge_end), Some(local_start), Some(local_end)) = (
                edge_start.try_real(),
                edge_end.try_real(),
                local_start.scalar(),
                local_end.scalar(),
            ) {
                // Native subdivisions can reparameterize their pieces. Keep
                // the existing scalar formula and avoid preparing root maps.
                let scale = ((edge_end - edge_start) / (local_end - local_start))
                    .map_err(GeometryError::Numeric)?;
                let offset = edge_start - &scale * local_start;
                return ParameterCorrespondence::affine(scale, offset);
            }
            let pcurve_start = pcurve.domain_start()?;
            let pcurve_end = pcurve.domain_end()?;
            if pcurve_start
                .affine_image(scale, offset)?
                .compare(edge_start)?
                == Ordering::Equal
                && pcurve_end.affine_image(scale, offset)?.compare(edge_end)? == Ordering::Equal
            {
                return Ok(source.clone());
            }
            Err(GeometryError::UnrepresentableParameter.into())
        }
    }
}

/// Scan a nonempty scalar list for exact extrema. Reject empty input
/// and propagate the first unresolved order.
pub(super) fn exact_real_min_max(values: &[Real]) -> Result<(Real, Real), BuildError> {
    let Some(first) = values.first() else {
        return Err(BuildError::Geometry(GeometryError::InvalidParameterDomain));
    };
    let mut min = first.clone();
    let mut max = first.clone();
    for value in values.iter().skip(1) {
        if decided_model_order(compare_reals(value, &min, crate::STRICT_PREDICATES))?
            == std::cmp::Ordering::Less
        {
            min = value.clone();
        }
        if decided_model_order(compare_reals(value, &max, crate::STRICT_PREDICATES))?
            == std::cmp::Ordering::Greater
        {
            max = value.clone();
        }
    }
    Ok((min, max))
}

/// Consume increasing subintervals by following unique exact endpoint
/// matches from the requested start. Each search is linear and removes
/// a match by swapping. Failure may leave a partially consumed list.
/// An empty list covers only coincident bounds.
pub(super) fn exact_intervals_cover(
    intervals: &mut Vec<(Real, Real)>,
    domain_start: &Real,
    domain_end: &Real,
) -> Result<bool, BuildError> {
    exact_intervals_cover_by(intervals, domain_start, domain_end, real_values_equal)
}

/// Follow a unique chain of nonempty increasing intervals using
/// the caller's exact equality test. This also supports selected
/// parameters without requiring scalar coordinates. Consume matches
/// in place and propagate the first unresolved comparison.
pub(super) fn exact_intervals_cover_by<T: Clone>(
    intervals: &mut Vec<(T, T)>,
    domain_start: &T,
    domain_end: &T,
    equal: impl Fn(&T, &T) -> Result<bool, BuildError>,
) -> Result<bool, BuildError> {
    let mut cursor = domain_start.clone();
    while !intervals.is_empty() {
        let mut continuation = None;
        for (index, (start, _)) in intervals.iter().enumerate() {
            if equal(start, &cursor)? {
                if continuation.is_some() {
                    return Ok(false);
                }
                continuation = Some(index);
            }
        }
        let Some(index) = continuation else {
            return Ok(false);
        };
        let (_, end) = intervals.swap_remove(index);
        cursor = end;
    }
    equal(&cursor, domain_end)
}

/// Decide whether two already congruent torus coordinates can use the
/// same chart value. If direct equality is unresolved, require both
/// strictly inside one period to exclude distinct seam representatives.
/// The caller must first prove agreement of the spatial maps.
pub(super) fn torus_parameter_coordinates_can_share_representative(
    left: &Real,
    right: &Real,
) -> bool {
    match compare_reals(left, right, crate::STRICT_PREDICATES) {
        PredicateOutcome::Decided {
            value: std::cmp::Ordering::Equal,
            ..
        } => true,
        PredicateOutcome::Decided { .. } => false,
        PredicateOutcome::Unknown { .. } => {
            // The caller has already certified identical spatial curve
            // parameterizations on one torus. Such constant coordinates are
            // congruent modulo tau. Keeping both strictly inside one period
            // rules out the distinct 0/tau seam representatives.
            let zero = Real::zero();
            let tau = Real::tau();
            [left, right].into_iter().all(|value| {
                compare_reals(value, &zero, crate::STRICT_PREDICATES).value()
                    == Some(std::cmp::Ordering::Greater)
                    && compare_reals(value, &tau, crate::STRICT_PREDICATES).value()
                        == Some(std::cmp::Ordering::Less)
            })
        }
    }
}

/// Insert a scalar into an increasing grid, keeping the existing entry
/// on exact equality. Leave the grid intact on comparison failure.
pub(super) fn insert_sorted_real(values: &mut Vec<Real>, value: &Real) -> Result<(), BuildError> {
    for index in 0..values.len() {
        match decided_model_order(compare_reals(
            value,
            &values[index],
            crate::STRICT_PREDICATES,
        ))? {
            std::cmp::Ordering::Less => {
                values.insert(index, value.clone());
                return Ok(());
            }
            std::cmp::Ordering::Equal => return Ok(()),
            std::cmp::Ordering::Greater => {}
        }
    }
    values.push(value.clone());
    Ok(())
}

/// Find a previously inserted grid coordinate by strict value equality.
/// Propagate undecided comparisons. Absence violates the grid invariant.
pub(super) fn exact_real_index(values: &[Real], value: &Real) -> Result<usize, BuildError> {
    for (index, candidate) in values.iter().enumerate() {
        if real_values_equal(candidate, value)? {
            return Ok(index);
        }
    }
    unreachable!("value was inserted into the exact grid")
}

/// Check coverage of a periodic half surface on an ordered parameter
/// grid. Each angular column must cover every transverse cell or none.
/// Use endpoint and midpoint signs of the sinusoidal radial projection
/// with width at most π/2 for selected and π for omitted columns. Require
/// selected width π and check any remaining seam gap on the other side.
/// Unknown signs or arithmetic failures propagate.
pub(super) fn certified_periodic_longitudinal_half_coverage(
    u_values: &[Real],
    v_values: &[Real],
    cells: &HashSet<(usize, usize)>,
    x: &Vector3,
    y: &Vector3,
    interior_normal: &Vector3,
) -> Result<bool, BuildError> {
    if u_values.len() < 2 || v_values.len() < 2 {
        return Ok(false);
    }
    let angular_span = u_values.last().expect("nonempty torus u grid") - &u_values[0];
    if decided_model_order(compare_reals(
        &angular_span,
        &Real::tau(),
        crate::STRICT_PREDICATES,
    ))? == std::cmp::Ordering::Greater
    {
        return Ok(false);
    }

    let quarter = (Real::pi() / Real::from(2)).map_err(GeometryError::Numeric)?;
    let signed_radial = |angle: &Real| {
        let radial = x.clone() * angle.clone().cos() + y.clone() * angle.clone().sin();
        radial.dot(interior_normal)
    };
    let mut selected_span = Real::zero();
    for u_cell in 0..u_values.len() - 1 {
        let width = &u_values[u_cell + 1] - &u_values[u_cell];
        if decided_model_order(compare_reals(
            &width,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != std::cmp::Ordering::Greater
        {
            return Ok(false);
        }
        let complete = (0..v_values.len() - 1).all(|v_cell| cells.contains(&(u_cell, v_cell)));
        let partial = (0..v_values.len() - 1).any(|v_cell| cells.contains(&(u_cell, v_cell)));
        if partial && !complete {
            return Ok(false);
        }
        let midpoint = ((&u_values[u_cell] + &u_values[u_cell + 1]) / Real::from(2))
            .map_err(GeometryError::Numeric)?;
        let start_order = decided_model_order(compare_reals(
            &signed_radial(&u_values[u_cell]),
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))?;
        let midpoint_order = decided_model_order(compare_reals(
            &signed_radial(&midpoint),
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))?;
        let end_order = decided_model_order(compare_reals(
            &signed_radial(&u_values[u_cell + 1]),
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))?;
        if complete {
            if decided_model_order(compare_reals(&width, &quarter, crate::STRICT_PREDICATES))?
                == std::cmp::Ordering::Greater
                || start_order == std::cmp::Ordering::Less
                || midpoint_order != std::cmp::Ordering::Greater
                || end_order == std::cmp::Ordering::Less
            {
                return Ok(false);
            }
            selected_span += width;
        } else {
            if decided_model_order(compare_reals(&width, &Real::pi(), crate::STRICT_PREDICATES))?
                == std::cmp::Ordering::Greater
                || start_order == std::cmp::Ordering::Greater
                || midpoint_order != std::cmp::Ordering::Less
                || end_order == std::cmp::Ordering::Greater
            {
                return Ok(false);
            }
        }
    }
    if !real_values_equal(&selected_span, &Real::pi())? {
        return Ok(false);
    }

    if decided_model_order(compare_reals(
        &angular_span,
        &Real::tau(),
        crate::STRICT_PREDICATES,
    ))? == std::cmp::Ordering::Less
    {
        let complement_start = u_values.last().expect("nonempty torus u grid");
        let complement_end = &u_values[0] + Real::tau();
        let midpoint = ((complement_start + &complement_end) / Real::from(2))
            .map_err(GeometryError::Numeric)?;
        if decided_model_order(compare_reals(
            &signed_radial(complement_start),
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? == std::cmp::Ordering::Greater
            || decided_model_order(compare_reals(
                &signed_radial(&midpoint),
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? != std::cmp::Ordering::Less
            || decided_model_order(compare_reals(
                &signed_radial(&complement_end),
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == std::cmp::Ordering::Greater
        {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Prove equality by a known zero difference or a strict comparison.
/// Return the caller's mismatch only for a decided difference.
pub(super) fn require_real_equal(
    left: &Real,
    right: &Real,
    mismatch: BuildError,
) -> Result<(), BuildError> {
    if (left - right).zero_status() == hyperreal::ZeroKnowledge::Zero {
        return Ok(());
    }
    match compare_reals(left, right, crate::STRICT_PREDICATES) {
        PredicateOutcome::Decided {
            value: std::cmp::Ordering::Equal,
            ..
        } => Ok(()),
        PredicateOutcome::Decided { .. } => Err(mismatch),
        PredicateOutcome::Unknown { needed, stage } => {
            Err(BuildError::Geometry(GeometryError::PredicateUnresolved {
                needed,
                stage,
            }))
        }
    }
}

/// Borrow the first chart coordinate for axis zero and the second
/// for axis one. Callers supply a planar axis index.
pub(super) fn curve_point_coordinate(point: &CurvePoint2, axis: usize) -> &Real {
    if axis == 0 { point.x() } else { point.y() }
}

/// Report the requested mismatch for unequal vectors while preserving
/// any predicate failure that prevented the comparison.
pub(super) fn require_vector_equal(
    left: &Vector3,
    right: &Vector3,
    mismatch: BuildError,
) -> Result<(), BuildError> {
    if vectors_equal(left, right)? {
        Ok(())
    } else {
        Err(mismatch)
    }
}

/// Accept three known zero differences immediately. Otherwise require
/// a strict point comparison and keep its uncertainty separate from the
/// caller's mismatch diagnostic.
pub(super) fn require_point_equal(
    left: &Point3,
    right: &Point3,
    mismatch: BuildError,
) -> Result<(), BuildError> {
    if [&left.x - &right.x, &left.y - &right.y, &left.z - &right.z]
        .into_iter()
        .all(|difference| difference.zero_status() == hyperreal::ZeroKnowledge::Zero)
    {
        return Ok(());
    }
    match point3_equal(left, right, crate::STRICT_PREDICATES) {
        PredicateOutcome::Decided { value: true, .. } => Ok(()),
        PredicateOutcome::Decided { value: false, .. } => Err(mismatch),
        PredicateOutcome::Unknown { needed, stage } => {
            Err(BuildError::Geometry(GeometryError::PredicateUnresolved {
                needed,
                stage,
            }))
        }
    }
}

/// Evaluate the requested point and test coincidence with the retained
/// vertex. If coincidence errors and the vertex has scalar coordinates,
/// try inverse location on the curve. Accept a matching parameter or
/// component, preserving the first failed candidate comparison when no
/// other candidate proves equality.
pub(super) fn require_curve_point_at_parameter(
    curve: &Curve3,
    parameter: &Parameter,
    point: &GeometricPoint3,
    mismatch: BuildError,
) -> Result<(), BuildError> {
    let evaluated = curve.point_at(parameter)?;
    let unresolved = match evaluated.coincides_with(point) {
        Ok(true) => return Ok(()),
        Ok(false) => return Err(mismatch),
        Err(error) => error,
    };
    let Some(coordinates) = point.try_coordinates() else {
        return Err(unresolved.into());
    };
    match curve.parameters_of(coordinates)? {
        CurveParameterLocation::EntireDomain => Ok(()),
        CurveParameterLocation::None => Err(mismatch),
        location @ CurveParameterLocation::Components(_) => {
            if location.contains(parameter, curve.domain())? {
                Ok(())
            } else {
                Err(mismatch)
            }
        }
        CurveParameterLocation::Parameters(parameters) => {
            let mut unresolved = None;
            for candidate in parameters {
                match candidate.compare(parameter) {
                    Ok(std::cmp::Ordering::Equal) => return Ok(()),
                    Ok(_) => {}
                    Err(error) => {
                        unresolved.get_or_insert(error);
                    }
                }
            }
            if let Some(error) = unresolved {
                Err(BuildError::Geometry(error))
            } else {
                Err(mismatch)
            }
        }
    }
}

/// Compute the full volume of an admitted positive-radius sphere
/// using exact π and division by three.
pub(super) fn sphere_volume(radius: &Real) -> Result<Real, GeometryError> {
    (Real::from(4) * Real::pi() * radius * radius * radius / Real::from(3))
        .map_err(GeometryError::Numeric)
}

/// Integrate the overlap of a ball with a coaxial finite cylinder
/// whose radius is at most the sphere radius. Clip the axial interval
/// to the sphere, then integrate spherical end caps and a cylindrical
/// core separately. Empty axial overlap contributes zero.
pub(super) fn sphere_finite_cylinder_overlap_volume(
    sphere: &CertifiedSphereShell,
    cylinder: &CertifiedSphereFiniteCylinderRegion,
) -> Result<Real, GeometryError> {
    let center_parameter = (&sphere.center - &cylinder.origin).dot(&cylinder.axis);
    let relative_min = &cylinder.v_min - &center_parameter;
    let relative_max = &cylinder.v_max - center_parameter;
    let maximum = |first: &Real, second: &Real| -> Result<Real, GeometryError> {
        Ok(
            if decided_model_order(compare_reals(first, second, crate::STRICT_PREDICATES))?
                == std::cmp::Ordering::Less
            {
                second.clone()
            } else {
                first.clone()
            },
        )
    };
    let minimum = |first: &Real, second: &Real| -> Result<Real, GeometryError> {
        Ok(
            if decided_model_order(compare_reals(first, second, crate::STRICT_PREDICATES))?
                == std::cmp::Ordering::Greater
            {
                second.clone()
            } else {
                first.clone()
            },
        )
    };
    let lower = maximum(&relative_min, &-sphere.radius.clone())?;
    let upper = minimum(&relative_max, &sphere.radius)?;
    if decided_model_order(compare_reals(&lower, &upper, crate::STRICT_PREDICATES))?
        != std::cmp::Ordering::Less
    {
        return Ok(Real::zero());
    }
    let half_height = (&sphere.radius * &sphere.radius - &cylinder.radius * &cylinder.radius)
        .sqrt()
        .map_err(GeometryError::Numeric)?;
    let sphere_primitive = |height: &Real| -> Result<Real, GeometryError> {
        let cubic = (height * height * height / Real::from(3)).map_err(GeometryError::Numeric)?;
        Ok(Real::pi() * (&sphere.radius * &sphere.radius * height - cubic))
    };
    let cylinder_primitive =
        |height: &Real| Real::pi() * &cylinder.radius * &cylinder.radius * height;
    let mut volume = Real::zero();
    let lower_cap_end = minimum(&upper, &-half_height.clone())?;
    if decided_model_order(compare_reals(
        &lower,
        &lower_cap_end,
        crate::STRICT_PREDICATES,
    ))? == std::cmp::Ordering::Less
    {
        volume += sphere_primitive(&lower_cap_end)? - sphere_primitive(&lower)?;
    }
    let core_start = maximum(&lower, &-half_height.clone())?;
    let core_end = minimum(&upper, &half_height)?;
    if decided_model_order(compare_reals(
        &core_start,
        &core_end,
        crate::STRICT_PREDICATES,
    ))? == std::cmp::Ordering::Less
    {
        volume += cylinder_primitive(&core_end) - cylinder_primitive(&core_start);
    }
    let upper_cap_start = maximum(&lower, &half_height)?;
    if decided_model_order(compare_reals(
        &upper_cap_start,
        &upper,
        crate::STRICT_PREDICATES,
    ))? == std::cmp::Ordering::Less
    {
        volume += sphere_primitive(&upper)? - sphere_primitive(&upper_cap_start)?;
    }
    Ok(volume)
}

/// Evaluate the lens volume of a certified intersecting sphere pair
/// from center separation and both radii. Requires distinct centers
/// and the partial-overlap case established by the shell proof.
pub(super) fn sphere_pair_intersection_volume(
    pair: &CertifiedSpherePairShell,
) -> Result<Real, GeometryError> {
    let distance = (&pair.second_center - &pair.first_center)
        .norm_squared()
        .sqrt()
        .map_err(GeometryError::Numeric)?;
    let radius_sum = &pair.first_radius + &pair.second_radius;
    let radius_difference = &pair.first_radius - &pair.second_radius;
    let overlap_depth = &radius_sum - &distance;
    let bracket = &distance * &distance + Real::from(2) * &distance * &radius_sum
        - Real::from(3) * &radius_difference * &radius_difference;
    (Real::pi() * &overlap_depth * overlap_depth * bracket / (Real::from(12) * distance))
        .map_err(GeometryError::Numeric)
}

/// Enclose all canonical vertices, spatial curves and validated faces. On a
/// finite planar, cylindrical, conical or extrusion trim, each coordinate is
/// affine along a ruling and its extrema are attained on the trim boundary.
/// The curve pass covers those boundaries. Other supports can have interior
/// extrema and supply their own conservative boxes. Only surfaces used by
/// faces contribute. Each bounded support is read once in first-face order.
pub(super) fn compute_bounds(data: &ModelData) -> Result<Option<Aabb>, GeometryError> {
    let mut bounds = None;
    for vertex in &data.vertices {
        if let Some(coordinates) = vertex.point.try_coordinates() {
            union_point_bounds(&mut bounds, coordinates, coordinates)?;
        } else {
            let enclosure = vertex.point.bounds()?;
            union_point_bounds(&mut bounds, &enclosure.mins, &enclosure.maxs)?;
        }
    }
    for curve in &data.curves {
        let curve_bounds = curve.bounds()?;
        union_point_bounds(&mut bounds, &curve_bounds.mins, &curve_bounds.maxs)?;
    }
    let mut visited = HashSet::new();
    for face in &data.faces {
        let id = face.surface();
        let surface = &data.surfaces[id.index()];
        match surface.kind() {
            SurfaceKind::Plane
            | SurfaceKind::Cylinder
            | SurfaceKind::Cone
            | SurfaceKind::Extrusion => continue,
            SurfaceKind::Sphere
            | SurfaceKind::Torus
            | SurfaceKind::Revolution
            | SurfaceKind::RationalBezier
            | SurfaceKind::Nurbs => {}
        }
        if visited.insert(id) {
            let crate::SurfaceBounds::Bounded(enclosure) = surface.bounds()? else {
                return Err(GeometryError::UnsupportedMeasurement);
            };
            union_point_bounds(&mut bounds, &enclosure.mins, &enclosure.maxs)?;
        }
    }
    Ok(bounds.map(|(mins, maxs)| Aabb::new(mins, maxs)))
}

/// Extend the running box by two already ordered corners using strict comparisons.
pub(super) fn union_point_bounds(
    bounds: &mut Option<(Point3, Point3)>,
    lower: &Point3,
    upper: &Point3,
) -> Result<(), GeometryError> {
    let Some((mins, maxs)) = bounds else {
        *bounds = Some((lower.clone(), upper.clone()));
        return Ok(());
    };
    update_min(&mut mins.x, &lower.x)?;
    update_min(&mut mins.y, &lower.y)?;
    update_min(&mut mins.z, &lower.z)?;
    update_max(&mut maxs.x, &upper.x)?;
    update_max(&mut maxs.y, &upper.y)?;
    update_max(&mut maxs.z, &upper.z)?;
    Ok(())
}

/// Replace a running lower bound only on a strictly smaller candidate.
/// An undecided comparison returns an error without changing the bound.
pub(super) fn update_min(current: &mut Real, candidate: &Real) -> Result<(), GeometryError> {
    if decided_model_order(compare_reals(candidate, current, crate::STRICT_PREDICATES))?
        == std::cmp::Ordering::Less
    {
        *current = candidate.clone();
    }
    Ok(())
}

/// Replace a running upper bound only on a strictly greater candidate.
/// An undecided comparison returns an error without changing the bound.
pub(super) fn update_max(current: &mut Real, candidate: &Real) -> Result<(), GeometryError> {
    if decided_model_order(compare_reals(candidate, current, crate::STRICT_PREDICATES))?
        == std::cmp::Ordering::Greater
    {
        *current = candidate.clone();
    }
    Ok(())
}

/// Measure the oriented closed path. Preserve construction and
/// classification failures and distinguish an unavailable area integral.
pub(super) fn curve_path_signed_area(path: &CurvePath2) -> Result<Real, GeometryError> {
    let area = crate::error::classified(path.boundary_loop()?.signed_area())?;
    resolve_planar_classification(area)?.ok_or(GeometryError::UnsupportedMeasurement)
}

/// The path's complete planar topology and winding, not its endpoint polygon.
pub(super) fn curve_path_orientation(
    path: &CurvePath2,
) -> Result<std::cmp::Ordering, GeometryError> {
    match path
        .simple_loop_orientation()
        .map_err(GeometryError::from)?
    {
        hypercurve::CurveLoopOrientation2::Counterclockwise => Ok(std::cmp::Ordering::Greater),
        hypercurve::CurveLoopOrientation2::Clockwise => Ok(std::cmp::Ordering::Less),
    }
}

/// Extract an exact order or report the refinement need and last
/// predicate stage without selecting an arbitrary tie.
pub(super) fn decided_model_order(
    outcome: PredicateOutcome<std::cmp::Ordering>,
) -> Result<std::cmp::Ordering, GeometryError> {
    match outcome {
        PredicateOutcome::Decided { value, .. } => Ok(value),
        PredicateOutcome::Unknown { needed, stage } => {
            Err(GeometryError::PredicateUnresolved { needed, stage })
        }
    }
}

/// Order spatial points lexicographically under strict predicates.
/// An unresolved coordinate comparison prevents a geometric order.
pub(super) fn exact_point_order(
    left: &Point3,
    right: &Point3,
) -> Result<std::cmp::Ordering, GeometryError> {
    match compare_point3_lexicographic(left, right, crate::STRICT_PREDICATES) {
        PredicateOutcome::Decided { value, .. } => Ok(value),
        PredicateOutcome::Unknown { needed, stage } => {
            Err(GeometryError::PredicateUnresolved { needed, stage })
        }
    }
}

/// Order trace keys by a fixed family rank and then defining data.
/// Compare affine sources recursively and retain control, knot and
/// weight order for splines. Some planar and tensor sources have no
/// supported canonical comparison. This ordering does not decide
/// equality of arbitrary geometric images.
pub(crate) fn compare_curve3_exact_data(
    left: &Curve3ExactData,
    right: &Curve3ExactData,
) -> Result<std::cmp::Ordering, GeometryError> {
    let rank = |data: &Curve3ExactData| match data {
        Curve3ExactData::Line(_) => 0_u8,
        Curve3ExactData::RationalBezier { .. } => 1,
        Curve3ExactData::Nurbs { .. } => 2,
        Curve3ExactData::EllipseArc(data) if data.circle => 3,
        Curve3ExactData::EllipseArc(_) => 4,
        Curve3ExactData::PlanarImage(_) => 5,
        Curve3ExactData::TensorImage(_) => 9,
        Curve3ExactData::Translation(_) => 6,
        Curve3ExactData::Rotation(_) => 7,
        Curve3ExactData::AffineImage(_) => 8,
    };
    let family = rank(left).cmp(&rank(right));
    if family != std::cmp::Ordering::Equal {
        return Ok(family);
    }
    match (left, right) {
        (Curve3ExactData::AffineImage(left), Curve3ExactData::AffineImage(right)) => {
            let order =
                compare_curve3_exact_data(&left.source.exact_data(), &right.source.exact_data())?;
            if order != std::cmp::Ordering::Equal {
                return Ok(order);
            }
            for (left, right) in left.transform.0.iter().zip(&right.transform.0) {
                let order = compare_real_slices(left, right)?;
                if order != std::cmp::Ordering::Equal {
                    return Ok(order);
                }
            }
            Ok(std::cmp::Ordering::Equal)
        }
        (Curve3ExactData::Rotation(left), Curve3ExactData::Rotation(right)) => {
            for axis in [crate::Axis::X, crate::Axis::Y, crate::Axis::Z] {
                let order = left.origin.compare_coordinate(&right.origin, axis)?;
                if order != std::cmp::Ordering::Equal {
                    return Ok(order);
                }
            }
            let order = exact_point_order(&left.axis_origin, &right.axis_origin)?;
            if order != std::cmp::Ordering::Equal {
                return Ok(order);
            }
            let order = compare_vector3(&left.axis, &right.axis)?;
            if order != std::cmp::Ordering::Equal {
                return Ok(order);
            }
            let order = left.angle_direction.cmp(&right.angle_direction);
            if order != std::cmp::Ordering::Equal {
                return Ok(order);
            }
            compare_real_slices(
                &[
                    left.domain.start().clone(),
                    left.domain.end().clone(),
                    left.angle_offset.clone(),
                ],
                &[
                    right.domain.start().clone(),
                    right.domain.end().clone(),
                    right.angle_offset.clone(),
                ],
            )
        }
        (Curve3ExactData::Translation(left), Curve3ExactData::Translation(right)) => {
            for axis in [crate::Axis::X, crate::Axis::Y, crate::Axis::Z] {
                let order = left.origin.compare_coordinate(&right.origin, axis)?;
                if order != std::cmp::Ordering::Equal {
                    return Ok(order);
                }
            }
            compare_vector3(&left.displacement, &right.displacement)
        }
        (Curve3ExactData::TensorImage(left), Curve3ExactData::TensorImage(right)) => {
            left.canonical_order(right)
        }
        (Curve3ExactData::PlanarImage(left), Curve3ExactData::PlanarImage(right)) => {
            let order = exact_point_order(&left.origin, &right.origin)?;
            if order != std::cmp::Ordering::Equal {
                return Ok(order);
            }
            for (a, b) in [(&left.u, &right.u), (&left.v, &right.v)] {
                let order = compare_vector3(a, b)?;
                if order != std::cmp::Ordering::Equal {
                    return Ok(order);
                }
            }
            for (a, b) in [
                (&left.source_scale, &right.source_scale),
                (&left.source_offset, &right.source_offset),
            ] {
                let order = decided_model_order(compare_reals(a, b, crate::STRICT_PREDICATES))?;
                if order != std::cmp::Ordering::Equal {
                    return Ok(order);
                }
            }
            if left.source == right.source {
                Ok(std::cmp::Ordering::Equal)
            } else {
                Err(GeometryError::UnsupportedIntersection)
            }
        }
        (Curve3ExactData::Line(left), Curve3ExactData::Line(right)) => {
            compare_point_pairs(&left.start, &left.end, &right.start, &right.end)
        }
        (
            Curve3ExactData::RationalBezier {
                control_points: left_points,
                weights: left_weights,
            },
            Curve3ExactData::RationalBezier {
                control_points: right_points,
                weights: right_weights,
            },
        ) => {
            let controls = compare_point3_slices(left_points, right_points)?;
            if controls != std::cmp::Ordering::Equal {
                return Ok(controls);
            }
            compare_real_slices(left_weights, right_weights)
        }
        (
            Curve3ExactData::Nurbs {
                degree: left_degree,
                control_points: left_points,
                weights: left_weights,
                knots: left_knots,
            },
            Curve3ExactData::Nurbs {
                degree: right_degree,
                control_points: right_points,
                weights: right_weights,
                knots: right_knots,
            },
        ) => {
            let degree = left_degree.cmp(right_degree);
            if degree != std::cmp::Ordering::Equal {
                return Ok(degree);
            }
            let controls = compare_point3_slices(left_points, right_points)?;
            if controls != std::cmp::Ordering::Equal {
                return Ok(controls);
            }
            let weights = compare_real_slices(left_weights, right_weights)?;
            if weights != std::cmp::Ordering::Equal {
                return Ok(weights);
            }
            compare_real_slices(left_knots, right_knots)
        }
        (Curve3ExactData::EllipseArc(left), Curve3ExactData::EllipseArc(right)) => {
            let center = exact_point_order(&left.center, &right.center)?;
            if center != std::cmp::Ordering::Equal {
                return Ok(center);
            }
            let x = compare_vector3(&left.x, &right.x)?;
            if x != std::cmp::Ordering::Equal {
                return Ok(x);
            }
            let y = compare_vector3(&left.y, &right.y)?;
            if y != std::cmp::Ordering::Equal {
                return Ok(y);
            }
            for (left_value, right_value) in [
                (&left.x_radius, &right.x_radius),
                (&left.y_radius, &right.y_radius),
                (&left.domain_start, &right.domain_start),
                (&left.domain_end, &right.domain_end),
                (&left.angle_at_start, &right.angle_at_start),
            ] {
                let order = decided_model_order(compare_reals(
                    left_value,
                    right_value,
                    crate::STRICT_PREDICATES,
                ))?;
                if order != std::cmp::Ordering::Equal {
                    return Ok(order);
                }
            }
            Ok(left.direction.cmp(&right.direction))
        }
        _ => unreachable!("equal exact-curve family ranks have matching variants"),
    }
}

/// Order directed endpoint pairs lexicographically, comparing second
/// points only on a tie and propagating undecided coordinates.
pub(super) fn compare_point_pairs(
    left_first: &Point3,
    left_second: &Point3,
    right_first: &Point3,
    right_second: &Point3,
) -> Result<std::cmp::Ordering, GeometryError> {
    let first = exact_point_order(left_first, right_first)?;
    if first != std::cmp::Ordering::Equal {
        return Ok(first);
    }
    exact_point_order(left_second, right_second)
}

/// Order spatial control lists by the first different point and then
/// by length. An unresolved comparison stops the scan.
pub(super) fn compare_point3_slices(
    left: &[Point3],
    right: &[Point3],
) -> Result<std::cmp::Ordering, GeometryError> {
    for (left_point, right_point) in left.iter().zip(right) {
        let order = exact_point_order(left_point, right_point)?;
        if order != std::cmp::Ordering::Equal {
            return Ok(order);
        }
    }
    Ok(left.len().cmp(&right.len()))
}

/// Compare common entries strictly in sequence and break a prefix tie
/// by length. No scalar is rounded for ordering.
pub(super) fn compare_real_slices(
    left: &[Real],
    right: &[Real],
) -> Result<std::cmp::Ordering, GeometryError> {
    for (left_value, right_value) in left.iter().zip(right) {
        let order = decided_model_order(compare_reals(
            left_value,
            right_value,
            crate::STRICT_PREDICATES,
        ))?;
        if order != std::cmp::Ordering::Equal {
            return Ok(order);
        }
    }
    Ok(left.len().cmp(&right.len()))
}

/// Order three components lexicographically, propagating the first
/// unresolved strict comparison.
pub(super) fn compare_vector3(
    left: &Vector3,
    right: &Vector3,
) -> Result<std::cmp::Ordering, GeometryError> {
    for index in 0..3 {
        let order = decided_model_order(compare_reals(
            &left[index],
            &right[index],
            crate::STRICT_PREDICATES,
        ))?;
        if order != std::cmp::Ordering::Equal {
            return Ok(order);
        }
    }
    Ok(std::cmp::Ordering::Equal)
}

/// Order straight cuts by their canonical lower and then upper
/// endpoints independently of the supplied traversal.
pub(super) fn compare_ordered_face_split_traces(
    left: &OrderedFaceSplitTrace,
    right: &OrderedFaceSplitTrace,
) -> Result<std::cmp::Ordering, GeometryError> {
    let lower = exact_point_order(&left.lower, &right.lower)?;
    if lower != std::cmp::Ordering::Equal {
        return Ok(lower);
    }
    exact_point_order(&left.upper, &right.upper)
}

/// Compare retained trace keys for partition insertion. Keep source
/// order on an unresolved predicate or an unavailable comparison between
/// two planar images or two tensor images. Pairwise intersections still
/// have to exclude overlaps. Other failures propagate.
pub(super) fn compare_ordered_surface_curve_traces(
    left: &OrderedSurfaceCurveTrace,
    right: &OrderedSurfaceCurveTrace,
) -> Result<std::cmp::Ordering, GeometryError> {
    let (left_data, right_data) = (left.exact_key.exact_data(), right.exact_key.exact_data());
    match compare_curve3_exact_data(&left_data, &right_data) {
        Ok(order) => Ok(order),
        Err(GeometryError::PredicateUnresolved { .. }) => {
            Ok(left.source_index.cmp(&right.source_index))
        }
        // Images over equal carriers with structurally distinct sources have
        // no canonical order, but they are not duplicates: insertion keeps
        // the caller order and the pairwise trace intersection still rejects
        // any overlap explicitly.
        Err(GeometryError::UnsupportedIntersection)
            if matches!(
                (&left_data, &right_data),
                (
                    Curve3ExactData::PlanarImage(_),
                    Curve3ExactData::PlanarImage(_)
                ) | (
                    Curve3ExactData::TensorImage(_),
                    Curve3ExactData::TensorImage(_)
                )
            ) =>
        {
            Ok(left.source_index.cmp(&right.source_index))
        }
        Err(error) => Err(error),
    }
}

/// Solve the plane Gram system at the ordered endpoints of an incident
/// trace. The caller has verified the planar support. Numeric failure
/// or a degenerate local segment prevents the split.
pub(super) fn projected_face_split_line(
    surface: &Surface,
    trace: &OrderedFaceSplitTrace,
) -> Result<LineSeg2, TopologyEditError> {
    let project = |point: &Point3| {
        let origin = surface
            .plane_origin()
            .expect("face-split projection prevalidates a plane");
        let (u, v) = surface
            .plane_directions()
            .expect("face-split projection prevalidates a plane");
        let displacement = point - origin;
        let uu = u.dot(u);
        let uv = u.dot(v);
        let vv = v.dot(v);
        let du = displacement.dot(u);
        let dv = displacement.dot(v);
        let determinant = &uu * &vv - &uv * &uv;
        Ok::<_, GeometryError>(CurvePoint2::new(
            ((&du * &vv - &dv * &uv) / &determinant).map_err(GeometryError::Numeric)?,
            ((&dv * &uu - &du * &uv) / determinant).map_err(GeometryError::Numeric)?,
        ))
    };
    LineSeg2::try_new(project(&trace.lower)?, project(&trace.upper)?)
        .map_err(GeometryError::from)
        .map_err(TopologyEditError::from)
}

/// Intersect a projected straight cut with each earlier line and
/// subdivide its spatial source at distinct interior crossings. Reject
/// overlap with both source indices and preserve uncertain intersections.
/// Return the pieces in increasing unit parameter order.
pub(super) fn arranged_face_split_segments(
    trace: &OrderedFaceSplitTrace,
    planar: &LineSeg2,
    prior_lines: &[(usize, LineSeg2)],
) -> Result<Vec<Curve3>, TopologyEditError> {
    let mut cuts = Vec::new();
    for (prior_source, prior) in prior_lines {
        match planar.intersect_line(prior).map_err(GeometryError::from)? {
            LineLineIntersection::None => {}
            LineLineIntersection::Point { a_param, .. } => {
                insert_face_split_cut(&mut cuts, a_param)?;
            }
            LineLineIntersection::Overlap { .. } => {
                return Err(TopologyEditError::OverlappingFaceSplitTraces {
                    first: *prior_source,
                    second: trace.source_index,
                });
            }
            LineLineIntersection::Uncertain { reason } => {
                return Err(GeometryError::PlanarClassificationUnresolved(reason).into());
            }
        }
    }

    let mut boundaries = Vec::with_capacity(cuts.len() + 2);
    boundaries.push(Real::zero());
    boundaries.extend(cuts);
    boundaries.push(Real::one());
    boundaries
        .windows(2)
        .map(|range| {
            Curve3::line(
                trace.curve.evaluate_real(&range[0])?,
                trace.curve.evaluate_real(&range[1])?,
            )
            .map_err(TopologyEditError::from)
        })
        .collect()
}

/// Keep only distinct, strictly interior unit parameters in increasing
/// order. Ignore endpoint hits and propagate unresolved comparisons.
pub(super) fn insert_face_split_cut(
    cuts: &mut Vec<Real>,
    parameter: Real,
) -> Result<(), TopologyEditError> {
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
                cuts.insert(index, parameter);
                return Ok(());
            }
            std::cmp::Ordering::Equal => return Ok(()),
            std::cmp::Ordering::Greater => {}
        }
    }
    cuts.push(parameter);
    Ok(())
}

/// Prefer an already certified native endpoint, while retaining the exact
/// curve image when no independent scalar point is available.
pub(super) fn retained_curve_endpoints(
    curve: &Curve3,
) -> Result<(GeometricPoint3, GeometricPoint3), GeometryError> {
    let endpoint = |native: Result<Point3, GeometryError>, parameter: &Parameter| match native {
        Ok(point) => Ok(point.into()),
        Err(
            GeometryError::UnrepresentableParameter
            | GeometryError::UnsupportedSelectedEvaluation
            | GeometryError::UnsupportedPcurveContour,
        ) => curve.point_at(parameter),
        Err(error) => Err(error),
    };
    Ok((
        endpoint(curve.start(), curve.domain().start())?,
        endpoint(curve.end(), curve.domain().end())?,
    ))
}
