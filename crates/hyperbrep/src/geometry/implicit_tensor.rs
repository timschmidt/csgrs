//! Exact sections of positive-weight rational Bézier tensors by analytic carriers.
//!
//! The homogenized sphere, cylinder, cone or ring-torus equation pulled back
//! through a positive-weight tensor is one bivariate polynomial on the unit
//! square. On a complete decomposition, each selected UV branch lifts through
//! the original tensor as a [`Curve3::tensor_image`]. A nonempty section
//! requires an injective chart. Cone sections additionally require the active
//! nappe to be resolved by the control hull.

use super::curve_implicit::ImplicitCarrier;
use super::*;
use crate::reservation::{
    collect_geometry, geometry_table, geometry_vec, push_geometry, reserve_geometry_slot,
};
use hypercurve::{PolynomialCurveSet2, RationalMap2};
use hypersolve::bivariate_arithmetic::bivariate_scale;
use hypersolve::bivariate_topology::{
    BivariateCurveDomain, BivariateTopologyConfig, decompose_bivariate_curve,
};
use hypersolve::{AlgebraicFiberRootIsolationConfig, BivariatePolynomial};

/// Intersects an implicit carrier with a rational Bézier tensor.
///
/// The tensor is `tensor_operand` of the original query. Its pcurves are the
/// retained UV branches; the analytic carrier's angular pcurves are not
/// algebraic in general and are published as unavailable rather than fitted.
pub(super) fn intersect(
    carrier: ImplicitCarrier<'_>,
    tensor: &Surface,
    tensor_operand: SurfaceIntersectionOperand,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    intersect_with(carrier, tensor, tensor_operand, Injectivity::Certify)
}

/// How a tensor's injectivity on the unit square is established.
#[derive(Clone, Copy)]
pub(super) enum Injectivity {
    /// Require an injective coordinate-plane projection certificate.
    Certify,
    /// The caller constructed the tensor as an injective exact chart, such as
    /// an atlas patch of a cylinder or ring torus with arcs under one turn.
    ByConstruction,
}

/// Resolve the cone nappe when applicable, then pull back the implicit equation.
/// A zero polynomial certifies containment. A nonempty set of branches or points
/// requires the selected injectivity proof before spatial components are published.
pub(super) fn intersect_with(
    carrier: ImplicitCarrier<'_>,
    tensor: &Surface,
    tensor_operand: SurfaceIntersectionOperand,
    injectivity: Injectivity,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    let SurfaceGeometry::RationalBezier(patch) = &tensor.data.geometry else {
        return Err(GeometryError::UnsupportedIntersection);
    };
    if let ImplicitCarrier::Cone(cone) = carrier {
        // Positive weights keep the patch in its control hull. A hull on the
        // closed upper side of the apex plane meets only the native nappe of
        // the double-cone equation, and a hull strictly below it misses the
        // nappe entirely. Other patches need a nappe selection.
        let signs = cone_height_signs(cone, patch)?;
        if signs == [true, false, false] {
            return Ok(SurfaceSurfaceIntersection::None);
        }
        if signs[0] {
            return Err(GeometryError::UnsupportedIntersection);
        }
    }
    let [x, y, z, weight] = surface_point::tensor_coefficients(patch.homogeneous_controls()?)?;
    let equation = pullback(carrier, [&x, &y, &z], &weight)?;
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
    if zero {
        return Ok(SurfaceSurfaceIntersection::ContainedSurface(tensor_operand));
    }
    let set = unit_square_zeros(&equation)?;
    if set.curves.is_empty() && set.points.is_empty() {
        return Ok(SurfaceSurfaceIntersection::None);
    }
    // Distinct UV components are distinct spatial components only when the
    // tensor is injective on the square. An injective coordinate-plane
    // projection is a sufficient whole-rectangle certificate; without one,
    // no incomplete or overlapping trace is published as complete.
    if matches!(injectivity, Injectivity::Certify) {
        certify_injective_tensor([&x, &y, &z], &weight)?;
    }
    tensor_image_sections(tensor, &set, tensor_operand)
}

/// Signs of the homogeneous axial control heights relative to the cone apex,
/// in negative, zero and positive order. Positive patch weights make a
/// one-sided hull sufficient to classify an entire image.
pub(super) fn cone_height_signs(
    cone: &ConeSurface,
    patch: &RationalBezierSurface,
) -> GeometryResult<[bool; 3]> {
    let mut signs = [false; 3];
    for row in patch.homogeneous_controls()? {
        for point in row {
            let axial = &cone.frame.z[0] * (&point.x - &cone.apex.x * &point.w)
                + &cone.frame.z[1] * (&point.y - &cone.apex.y * &point.w)
                + &cone.frame.z[2] * (&point.z - &cone.apex.z * &point.w);
            signs[match decided_order(compare_reals(
                &axial,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? {
                Ordering::Less => 0,
                Ordering::Equal => 1,
                Ordering::Greater => 2,
            }] = true;
        }
    }
    Ok(signs)
}

/// Publishes a complete unit-square zero set of an injective tensor as
/// tensor-image sections. The tensor's pcurves are the retained UV branches;
/// the other operand's pcurves are unavailable. Check both output arrays
/// before publishing any component, including for mixed sections.
pub(super) fn tensor_image_sections(
    tensor: &Surface,
    set: &UnitSquareZeros,
    tensor_operand: SurfaceIntersectionOperand,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    let mut curves = reserved_geometry_buffer(set.curves.len())?;
    for uv in &set.curves {
        // The spatial chart equals the source chart, matching the retained
        // pcurve's identity correspondence.
        let curve = Curve3::from_tensor_image(TensorCurve3 {
            surface: tensor.clone(),
            source: uv.clone(),
            source_scale: Real::one(),
            source_offset: Real::zero(),
        })?;
        let retained = SurfaceIntersectionPcurve::retained_curve(uv.clone())?;
        let unavailable = SurfaceIntersectionPcurve::unsupported(curve.domain().clone());
        let mut section = match tensor_operand {
            SurfaceIntersectionOperand::First => {
                SurfaceIntersectionCurve::new(curve, retained, unavailable)
            }
            SurfaceIntersectionOperand::Second => {
                SurfaceIntersectionCurve::new(curve, unavailable, retained)
            }
        };
        section.image_certificates = match tensor_operand {
            SurfaceIntersectionOperand::First => [true, false],
            SurfaceIntersectionOperand::Second => [false, true],
        };
        // A reflected branch keeps its original selected graph and exponent.
        section.polynomial_contact_exponent = uv
            .polynomial_branch()
            .map(|branch| branch.defining_exponent());
        curves.push(section);
    }
    let points = collect_geometry(set.points.iter().map(|uv| tensor.point_at(uv)))?;
    Ok(SurfaceSurfaceIntersection::from_points_and_traces(
        points, curves,
    ))
}

/// Form `W^k F(X/W)` from homogeneous tensor coordinates. Spheres,
/// cylinders and cones use k=2 and a torus uses k=4. The caller must
/// check the cone nappe separately and establish W ≠ 0 to interpret
/// zeros as contacts. All sums and products retain their stored padding.
/// A refused copy, table or row returns numeric exhaustion before any
/// zero test. Individual scalar operations can still allocate.
pub(super) fn pullback(
    carrier: ImplicitCarrier<'_>,
    coordinates: [&BivariatePolynomial; 3],
    weight: &BivariatePolynomial,
) -> GeometryResult<BivariatePolynomial> {
    let displacement = tensor::displaced_coordinates(coordinates, weight, carrier.origin())?;
    let square = |p: &BivariatePolynomial| p.product(p);
    let squared_norm = square(&displacement[0])?
        .sum(&square(&displacement[1])?)?
        .sum(&square(&displacement[2])?)?;
    let axial = tensor::projection(&displacement, carrier.axis())?;
    let weight_squared = square(weight)?;
    let radial_squared = || squared_norm.difference(&square(&axial)?);
    Ok(match carrier {
        ImplicitCarrier::Sphere(surface) => squared_norm.difference(&bivariate_scale(
            weight_squared,
            &(&surface.radius * &surface.radius),
        ))?,
        ImplicitCarrier::Cylinder(surface) => radial_squared()?.difference(&bivariate_scale(
            weight_squared,
            &(&surface.radius * &surface.radius),
        ))?,
        ImplicitCarrier::Cone(surface) => {
            let sin = surface.semi_angle.clone().sin();
            let cos = surface.semi_angle.clone().cos();
            bivariate_scale(radial_squared()?, &(&cos * &cos))
                .difference(&bivariate_scale(square(&axial)?, &(&sin * &sin)))?
        }
        ImplicitCarrier::Torus(surface) => {
            let major_squared = &surface.major_radius * &surface.major_radius;
            let minor_squared = &surface.minor_radius * &surface.minor_radius;
            let shifted = squared_norm.sum(&bivariate_scale(
                tensor::copy_pullback(&weight_squared)?,
                &(&major_squared - minor_squared),
            ))?;
            square(&shifted)?.difference(&bivariate_scale(
                weight_squared.product(&radial_squared()?)?,
                &(Real::from(4) * major_squared),
            ))?
        }
    })
}

/// Try the xy, xz and yz rational projections, in order. An injectivity
/// certificate for one projection proves injectivity of the spatial tensor
/// on the closed unit square. All three sufficient tests can decline.
pub(super) fn certify_injective_tensor(
    coordinates: [&BivariatePolynomial; 3],
    weight: &BivariatePolynomial,
) -> GeometryResult<()> {
    let rectangle = resolve_planar_classification(hypercurve::Aabb2::from_points(&[
        CurvePoint2::new(Real::zero(), Real::zero()),
        CurvePoint2::new(Real::one(), Real::one()),
    ]))?;
    for (first, second) in [(0, 1), (0, 2), (1, 2)] {
        let map = RationalMap2::new(
            [
                tensor::copy_pullback(coordinates[first])?,
                tensor::copy_pullback(coordinates[second])?,
            ],
            tensor::copy_pullback(weight)?,
        );
        if certify_projection(&map, &rectangle)? {
            return Ok(());
        }
    }
    Err(GeometryError::UnsupportedIntersection)
}

/// Test a single rational projection on the given closed rectangle. A predicate
/// or capability blocker permits a different projection. An invalid denominator
/// or resource refusal remains an error for every consumer of this certificate.
pub(super) fn certify_projection(
    map: &RationalMap2,
    domain: &hypercurve::Aabb2,
) -> GeometryResult<bool> {
    match map
        .certify_injective_on(domain)
        .map_err(GeometryError::from)
    {
        Ok(()) => Ok(true),
        Err(error) if error.allows_alternative_proof() => Ok(false),
        Err(error) => Err(error),
    }
}

/// Intersect two UV branches for a consumer that needs isolated contacts.
/// A partial span-pair report retains its decision reason. An overlap or a
/// positive-dimensional parameter component needs a different result carrier.
pub(super) fn isolated_crossings(
    first: &Curve2,
    second: &Curve2,
) -> GeometryResult<hypercurve::CurveIntersectionResult2> {
    let report = first.intersect_curve(second)?;
    if let Some(error) = GeometryError::from_intersection_blockers(&report) {
        return Err(error);
    }
    if !report.overlaps().is_empty() || !report.parameter_components().is_empty() {
        return Err(GeometryError::UnsupportedIntersection);
    }
    Ok(report)
}

/// The complete real zero set of a bivariate polynomial on the unit square:
/// selected branches and isolated points in the original UV chart.
pub(super) struct UnitSquareZeros {
    /// Finite, selected parameter-plane branches, including their endpoints.
    pub(super) curves: Vec<Curve2>,
    /// Isolated UV zeros, including points that require a retained selector.
    pub(super) points: Vec<hypercurve::CurvePoint2>,
}

/// Request the complete native unit-square topology first, including any
/// vertical components it can represent. On a vertical-component refusal,
/// try exact axis factors and, when applicable, exchange the chart axes.
/// The exchanged result maps its points and curves back to the original UV
/// plane. Configured topology and root-isolation limits apply.
pub(super) fn unit_square_zeros(equation: &BivariatePolynomial) -> GeometryResult<UnitSquareZeros> {
    use hypersolve::bivariate_topology::BivariateTopologyError;
    let vertical = |error: &GeometryError| {
        matches!(
            error,
            GeometryError::PolynomialTopology(BivariateTopologyError::VerticalComponent)
        )
    };
    match native_zeros(equation) {
        Err(error) if vertical(&error) => match axis_factor_zeros(equation) {
            Ok(zeros) => Ok(zeros),
            Err(error) if error.is_resource_failure() => Err(error),
            Err(axis_error) => match swapped_zeros(equation) {
                Err(error) if vertical(&error) => Err(axis_error),
                other => other,
            },
        },
        other => other,
    }
}

/// Construct selected branches and isolated points from Hypersolve topology
/// on [0, 1]² using the default topology and algebraic fiber limits.
fn decompose_unit_square(equation: &BivariatePolynomial) -> GeometryResult<PolynomialCurveSet2> {
    let domain = BivariateCurveDomain {
        first: [Real::zero(), Real::one()],
        second: [Real::zero(), Real::one()],
    };
    decompose_rectangle(equation, &domain)
}

/// Select all real branches and isolated events on the supplied closed rectangle.
pub(super) fn decompose_rectangle(
    equation: &BivariatePolynomial,
    domain: &BivariateCurveDomain,
) -> GeometryResult<PolynomialCurveSet2> {
    let topology = decompose_bivariate_curve(equation, domain, BivariateTopologyConfig::default())
        .map_err(GeometryError::PolynomialTopology)?;
    Ok(PolynomialCurveSet2::from_topology(
        topology,
        AlgebraicFiberRootIsolationConfig::default(),
    )?)
}

/// Copy the native chart's branches and isolated selectors into checked
/// collections. Neither table escapes if the second reservation fails.
fn native_zeros(equation: &BivariatePolynomial) -> GeometryResult<UnitSquareZeros> {
    let set = decompose_unit_square(equation)?;
    Ok(UnitSquareZeros {
        curves: copy_slice(set.curves())?,
        points: copy_slice(set.isolated_points())?,
    })
}

/// Decompose with the second parameter first, then exchange both result
/// coordinates through the exact linear map (v, u) ↦ (u, v).
/// A refused transpose is a topology storage failure. It cannot
/// authorize a different projection or an empty intersection.
fn swapped_zeros(equation: &BivariatePolynomial) -> GeometryResult<UnitSquareZeros> {
    use hypersolve::bivariate_arithmetic::bivariate_swap_parameters;
    let exchanged = bivariate_swap_parameters(equation).map_err(|_| {
        GeometryError::PolynomialTopology(
            hypersolve::bivariate_topology::BivariateTopologyError::StorageUnavailable,
        )
    })?;
    let set = decompose_unit_square(&exchanged)?;
    let swap = RationalMap2::new(
        [
            tensor::v_pullback()?,
            BivariatePolynomial::new(geometry_vec([
                geometry_vec([Real::zero()])?,
                geometry_vec([Real::one()])?,
            ])?),
        ],
        tensor::constant_pullback(Real::one())?,
    );
    Ok(UnitSquareZeros {
        curves: collect_geometry(
            set.curves()
                .iter()
                .map(|curve| curve.rational_image(&swap).map_err(GeometryError::from)),
        )?,
        points: collect_geometry(
            set.isolated_points()
                .iter()
                .map(|point| point.rational_image(&swap).map_err(GeometryError::from)),
        )?,
    })
}

/// The zero set of `f(u) g(v) R(u, v)` as the union of the three parts' zero
/// sets, with branches split at their mutual crossings. The factors come from
/// Hypersolve's exact axis-content extraction, so the parts share no curve
/// component and meet only at finitely many points.
/// Refused part, cut or result tables interrupt the decomposition.
/// Keep the vertical fallback workspace out of ordinary topology calls.
#[inline(never)]
fn axis_factor_zeros(equation: &BivariatePolynomial) -> GeometryResult<UnitSquareZeros> {
    use super::curve_implicit;
    use hypersolve::bivariate_topology::BivariateTopologyError;
    use hypersolve::curve_resultant::{
        BivariatePolynomialAxisFactorStatus as Factor,
        extract_bivariate_polynomial_system_axis_factors,
    };
    let report = extract_bivariate_polynomial_system_axis_factors(equation, equation);
    let [remainder, _] = match report.status {
        Factor::Reduced => Ok(report
            .reduced_equations
            .expect("a reduced report carries both equations")),
        Factor::StorageUnavailable => Err(BivariateTopologyError::StorageUnavailable),
        Factor::BudgetExhausted => Err(BivariateTopologyError::BudgetExhausted),
        Factor::ZeroSystem => Err(BivariateTopologyError::ZeroPolynomial),
        Factor::UnsupportedCoefficient => Err(BivariateTopologyError::UnsupportedCoefficient),
        Factor::DivisionFailed => Err(BivariateTopologyError::Undecided),
        Factor::Primitive => Err(BivariateTopologyError::VerticalComponent),
    }
    .map_err(GeometryError::PolynomialTopology)?;
    // The pure-u factor's components are the vertical chords u = r over its
    // roots in [0, 1]. Hypercurve's native line authority intersects chords
    // with branches of either remaining part in their own chart; a root
    // without a scalar view has no exact chord yet and stays typed.
    let mut chords = Vec::new();
    let mut parts = reserved_geometry_buffer(3)?;
    if report.first_parameter_factor.len() > 1 {
        for (root, _) in curve_implicit::roots(power_to_bernstein(&report.first_parameter_factor)?)?
        {
            let Some(value) = root.try_real() else {
                return Err(GeometryError::UnsupportedIntersection);
            };
            push_geometry(
                &mut chords,
                Curve2::try_from(hypercurve::LineSeg2::try_new(
                    hypercurve::Point2::new(value.clone(), Real::zero()),
                    hypercurve::Point2::new(value.clone(), Real::one()),
                )?)?,
            )?;
        }
        parts.push(BivariatePolynomial::new(collect_geometry(
            report
                .first_parameter_factor
                .iter()
                .map(|coefficient| geometry_vec([coefficient.clone()])),
        )?));
    }
    if report.second_parameter_factor.len() > 1 {
        parts.push(BivariatePolynomial::new(geometry_vec([
            report.second_parameter_factor
        ])?));
    }
    let remainder_is_constant = remainder.coefficients.iter().enumerate().all(|(i, row)| {
        row.iter()
            .enumerate()
            .all(|(j, c)| i + j == 0 || c.definitely_zero())
    });
    if !remainder_is_constant {
        parts.push(remainder);
    }
    let mut zeros = reserved_geometry_buffer(parts.len())?;
    for (index, part) in parts.iter().enumerate() {
        zeros.push(if index == 0 && report.first_parameter_factor.len() > 1 {
            UnitSquareZeros {
                curves: std::mem::take(&mut chords),
                points: Vec::new(),
            }
        } else {
            native_zeros(part)?
        });
    }
    // Exact crossing parameters of each branch with every other part.
    let mut cuts: Vec<Vec<Vec<Parameter>>> = collect_geometry(
        zeros
            .iter()
            .map(|part| geometry_table(part.curves.iter().map(|_| Vec::new()))),
    )?;
    for first in 0..zeros.len() {
        for second in first + 1..zeros.len() {
            for (a, curve_a) in zeros[first].curves.iter().enumerate() {
                for (b, curve_b) in zeros[second].curves.iter().enumerate() {
                    let crossing = isolated_crossings(curve_a, curve_b)?;
                    for contact in crossing.contacts() {
                        push_geometry(
                            &mut cuts[first][a],
                            Parameter::from(contact.first().parameter()?),
                        )?;
                        push_geometry(
                            &mut cuts[second][b],
                            Parameter::from(contact.second().parameter()?),
                        )?;
                    }
                }
            }
        }
    }
    let vanishes = tensor::pullback_zero_test();
    let mut result = UnitSquareZeros {
        curves: Vec::new(),
        points: Vec::new(),
    };
    for (index, part) in zeros.into_iter().enumerate() {
        for (curve, mut parameters) in part.curves.into_iter().zip(cuts[index].drain(..)) {
            let start = Parameter::from(curve.parameter_domain().start().clone());
            let end = Parameter::from(curve.parameter_domain().end().clone());
            // Strictly interior cuts, ordered and without repeats.
            let mut interior: Vec<Parameter> = Vec::new();
            for parameter in parameters.drain(..) {
                if parameter.compare(&start)? != Ordering::Greater
                    || parameter.compare(&end)? != Ordering::Less
                {
                    continue;
                }
                let mut position = interior.len();
                let mut duplicate = false;
                for (k, existing) in interior.iter().enumerate() {
                    match existing.compare(&parameter)? {
                        Ordering::Equal => {
                            duplicate = true;
                            break;
                        }
                        Ordering::Greater => {
                            position = k;
                            break;
                        }
                        Ordering::Less => {}
                    }
                }
                if !duplicate {
                    reserve_geometry_slot(&mut interior)?;
                    interior.insert(position, parameter);
                }
            }
            if interior.is_empty() {
                push_geometry(&mut result.curves, curve)?;
                continue;
            }
            let mut lower = start;
            for upper in interior.into_iter().chain([end]) {
                let piece = curve.subcurve(lower.into(), upper.curve_parameter().clone())?;
                push_geometry(&mut result.curves, piece)?;
                lower = upper;
            }
        }
        'point: for point in part.points {
            for (other, polynomial) in parts.iter().enumerate() {
                if other != index && vanishes(&point, polynomial)? {
                    continue 'point;
                }
            }
            push_geometry(&mut result.points, point)?;
        }
    }
    Ok(result)
}

/// Bernstein coefficients on `[0, 1]` of a nonempty power-basis polynomial, given by
/// `b_k = sum_{i <= k} C(k, i) / C(n, i) a_i`. Reserve the whole output
/// before evaluating the first coefficient.
fn power_to_bernstein(power: &[Real]) -> GeometryResult<Vec<Real>> {
    let degree = power.len() - 1;
    let binomial = |n: usize, k: usize| -> Real {
        let mut value = Real::one();
        for i in 0..k {
            value = (value * Real::from((n - i) as i64) / Real::from((i + 1) as i64))
                .expect("nonzero factorial denominators");
        }
        value
    };
    geometry_table((0..power.len()).map(|k| {
        (0..=k).fold(Real::zero(), |total, i| {
            total
                + (binomial(k, i) / binomial(degree, i))
                    .expect("binomial coefficients are positive")
                    * &power[i]
        })
    }))
}

#[cfg(test)]
/// Axis-factor decomposition, exact mutual cuts and retry after exhaustion.
mod axis_factor_tests {
    use super::*;

    /// Form an exact fixture ratio with a nonzero denominator.
    fn q(n: i64, d: i64) -> Real {
        (Real::from(n) / Real::from(d)).unwrap()
    }

    /// Construct a bivariate polynomial from ascending u rows of ascending v coefficients.
    fn poly(rows: Vec<Vec<Real>>) -> BivariatePolynomial {
        BivariatePolynomial::new(rows)
    }

    /// Exchanging both axes must transport a selected graph and an
    /// isolated zero back to the original UV frame. On u = v², v = 1/2
    /// selects (1/4, 1/2), also the sole zero of (4u−1)² + (2v−1)².
    #[test]
    fn exchanged_tensor_graph_and_isolated_point() {
        let graph = poly(vec![vec![0.into(), 0.into(), (-1).into()], vec![1.into()]]);
        let isolated = poly(vec![
            vec![2.into(), (-4).into(), 4.into()],
            vec![(-8).into()],
            vec![16.into()],
        ]);
        let expected = hypercurve::CurvePoint2::from(CurvePoint2::new(q(1, 4), q(1, 2)));
        for policy in [
            hypercurve::PredicatePolicy::STRICT,
            hypercurve::PredicatePolicy::APPROXIMATE_512,
        ] {
            let outcome = hypercurve::evaluate_under(policy, || {
                let arcs = swapped_zeros(&graph).unwrap();
                let points = swapped_zeros(&isolated).unwrap();
                assert!(arcs.points.is_empty() && points.curves.is_empty());
                let ([arc], [point]) = (arcs.curves.as_slice(), points.points.as_slice()) else {
                    panic!("expected one graph and one isolated point")
                };
                assert!(point.coincides_with(&expected).unwrap());
                let middle = arc.point_at(&q(1, 2).into()).unwrap();
                assert!(middle.coincides_with(point).unwrap());
                let tail = arc.subcurve(q(1, 2).into(), Real::one().into()).unwrap();
                assert!(
                    tail.reversed()
                        .unwrap()
                        .end()
                        .coincides_with(point)
                        .unwrap()
                );
            });
            assert_eq!(outcome.certainty(), hypercurve::CurveCertainty::Certified);
        }
    }

    /// Every projection shares one denominator. Trying another coordinate pair
    /// cannot cure an identically zero weight, but can certify a valid yz chart.
    #[test]
    fn spatial_projection_keeps_a_zero_denominator_failure() {
        let zero = poly(vec![vec![0.into()]]);
        let u = poly(vec![vec![0.into()], vec![1.into()]]);
        let v = poly(vec![vec![0.into(), 1.into()]]);
        let coordinates = [&zero, &u, &v];
        assert!(matches!(
            certify_injective_tensor(coordinates, &zero),
            Err(GeometryError::PlanarCurve(
                hypercurve::ExactCurveError::Invalid {
                    cause: hypercurve::CurveError::ZeroRationalPointDenominator,
                    ..
                }
            ))
        ));
        assert_eq!(
            certify_injective_tensor(coordinates, &poly(vec![vec![1.into()]])),
            Ok(())
        );
    }

    /// A rational constant with a vanishing denominator cannot contribute an
    /// isolated preimage. Preserve its pair blocker. Restricting away from the
    /// pole gives a complete point-image component, still outside this consumer.
    #[test]
    fn isolated_tensor_crossings_distinguish_blockers_from_components() {
        let curve = Curve2::try_from(
            hypercurve::RationalBezier2::from_homogeneous_controls(
                [-1, 0, 1]
                    .map(|w| hypercurve::HomogeneousControl2::new(0.into(), 0.into(), w.into()))
                    .to_vec(),
            )
            .unwrap(),
        )
        .unwrap();
        let line = Curve2::try_from(
            hypercurve::LineSeg2::try_new(
                CurvePoint2::from_values(-1, 0),
                CurvePoint2::from_values(1, 0),
            )
            .unwrap(),
        )
        .unwrap();
        let report = curve.intersect_curve(&line).unwrap();
        let [blocker] = report.blockers() else {
            panic!("one unresolved pair")
        };
        assert_eq!(
            isolated_crossings(&curve, &line).unwrap_err(),
            GeometryError::PlanarClassificationUnresolved(blocker.kind().uncertainty_reason())
        );
        let trim = curve.subcurve(Real::zero().into(), q(1, 4).into()).unwrap();
        let finite = trim.intersect_curve(&line).unwrap();
        assert!(finite.is_complete());
        assert_eq!(finite.parameter_components().len(), 1);
        assert_eq!(
            isolated_crossings(&trim, &line).unwrap_err(),
            GeometryError::UnsupportedIntersection
        );
    }

    /// A refused axis-content extraction keeps the solver's work reason.
    /// Restoring the budget on the same equation recovers both split lines.
    #[test]
    fn axis_factor_exhaustion_preserves_the_reason_and_allows_retry() {
        let equation = poly(vec![
            vec![1.into(), (-2).into()],
            vec![(-2).into(), 4.into()],
        ]);
        let mut observed = None;
        let denied = crate::OperationContext::strict(crate::WorkBudget::ZERO)
            .evaluate(|| observed = axis_factor_zeros(&equation).err());
        assert_eq!(denied.result.unwrap_err().limit(), 0);
        assert_eq!(
            observed,
            Some(GeometryError::PolynomialTopology(
                hypersolve::bivariate_topology::BivariateTopologyError::BudgetExhausted
            ))
        );
        // The cut matrix must hold both branch lists and both sides
        // of the crossing. Refusal cannot leave a seam unsplit.
        for skip in 0..2 {
            assert!(matches!(
                crate::reservation::with_refused_reservation::<Parameter, _>(skip, || {
                    axis_factor_zeros(&equation)
                }),
                Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
            ));
        }
        let retry = axis_factor_zeros(&equation).unwrap();
        assert_eq!(retry.curves.len(), 4);
        assert!(retry.points.is_empty());
    }

    /// (2u - 1)(2v - 1) has line components in both directions: the two lines
    /// are split at their crossing (1/2, 1/2) into four branches.
    #[test]
    fn crossing_axis_lines_split_at_their_crossing() {
        let lines = poly(vec![
            vec![1.into(), (-2).into()],
            vec![(-2).into(), 4.into()],
        ]);
        let zeros = unit_square_zeros(&lines).unwrap();
        assert_eq!(zeros.curves.len(), 4);
        assert!(zeros.points.is_empty());
        let mut ending_at_centre = 0;
        for curve in &zeros.curves {
            let (start, end) = curve.parameter_endpoints();
            for parameter in [start, end] {
                let point = curve.point_at(parameter).unwrap();
                let at_half = |a: i64, b: i64| {
                    point
                        .affine_form(a.into(), b.into(), Real::zero())
                        .compare_to_real(&q(1, 2))
                        .unwrap()
                        == Ordering::Equal
                };
                if at_half(1, 0) && at_half(0, 1) {
                    ending_at_centre += 1;
                }
            }
        }
        assert_eq!(ending_at_centre, 4);
    }

    /// Adding the circle (u - 1/2)^2 + (v - 1/2)^2 = 1/16: each line is cut
    /// at the other line and twice by the circle (four pieces each), and the
    /// circle's two branches (split at u = 1/4, 3/4) are cut once each by
    /// u = 1/2, so the set has twelve branches.
    #[test]
    fn remainder_branches_split_at_axis_lines() {
        let lines = poly(vec![
            vec![1.into(), (-2).into()],
            vec![(-2).into(), 4.into()],
        ]);
        let circle = poly(vec![
            vec![q(7, 16), (-1).into(), 1.into()],
            vec![(-1).into()],
            vec![1.into()],
        ]);
        let zeros = unit_square_zeros(&lines.product(&circle).unwrap()).unwrap();
        assert_eq!(zeros.curves.len(), 12);
        assert!(zeros.points.is_empty());
    }

    /// (8u^3 - 2)(2v - 1) has one vertical and one horizontal component.
    /// Native selected vertical charts consume the cubic root directly;
    /// their shared crossing splits the two components into four arcs.
    #[test]
    fn cubic_axis_components_keep_native_crossings_without_scalar_views() {
        let cubic = poly(vec![
            vec![(-2).into()],
            vec![0.into()],
            vec![0.into()],
            vec![8.into()],
        ]);
        let horizontal = poly(vec![vec![(-1).into(), 2.into()]]);
        let equation = cubic.product(&horizontal).unwrap();
        let outcome = hypercurve::evaluate_under(hypercurve::PredicatePolicy::STRICT, || {
            unit_square_zeros(&equation)
        });
        assert_eq!(outcome.certainty(), hypercurve::CurveCertainty::Certified);
        let zeros = outcome.into_unverified().unwrap();
        assert_eq!(zeros.curves.len(), 4);
        assert!(zeros.points.is_empty());
        let mut factors = [0; 2];
        let mut boundary = [0; 4];
        let mut crossing: Option<hypercurve::CurvePoint2> = None;
        for curve in &zeros.curves {
            let branch = curve.polynomial_branch().unwrap();
            assert!(branch.certify_polynomial_identity(&equation).is_decided());
            let vertical = branch.certify_polynomial_identity(&cubic).is_decided();
            let horizontal = branch.certify_polynomial_identity(&horizontal).is_decided();
            assert_ne!(vertical, horizontal);
            factors[usize::from(horizontal)] += 1;
            let mut crossing_ends = 0;
            for point in [curve.start(), curve.end()] {
                let x = point.affine_form(1.into(), 0.into(), 0.into());
                let y = point.affine_form(0.into(), 1.into(), 0.into());
                let sides = [
                    x.compare_to_real(&0.into()).unwrap().is_eq(),
                    x.compare_to_real(&1.into()).unwrap().is_eq(),
                    y.compare_to_real(&0.into()).unwrap().is_eq(),
                    y.compare_to_real(&1.into()).unwrap().is_eq(),
                ];
                if let Some(side) = sides.iter().position(|side| *side) {
                    assert_eq!(sides.iter().filter(|side| **side).count(), 1);
                    boundary[side] += 1;
                } else {
                    // 8u^3-2 is strictly increasing here, so this isolator
                    // and v=1/2 identify the unique crossing independently.
                    assert!(x.compare_to_real(&q(1, 2)).unwrap().is_gt());
                    assert!(x.compare_to_real(&q(3, 4)).unwrap().is_lt());
                    assert!(y.compare_to_real(&q(1, 2)).unwrap().is_eq());
                    assert!(
                        point
                            .rational_form(cubic.clone(), poly(vec![vec![1.into()]]))
                            .unwrap()
                            .compare_to_real(&Real::zero())
                            .unwrap()
                            .is_eq()
                    );
                    assert!(point.coordinates().is_none());
                    if let Some(previous) = &crossing {
                        assert!(point.coincides_with(previous).unwrap());
                    } else {
                        crossing = Some(point.clone());
                    }
                    crossing_ends += 1;
                }
            }
            assert_eq!(crossing_ends, 1);
        }
        assert_eq!(factors, [2, 2]);
        assert_eq!(boundary, [1, 1, 1, 1]);
        assert!(crossing.is_some());

        let probe: Curve2 = hypercurve::LineSeg2::try_new(
            hypercurve::Point2::new(0.into(), q(1, 4)),
            hypercurve::Point2::new(1.into(), q(1, 4)),
        )
        .unwrap()
        .try_into()
        .unwrap();
        for reversed in [false, true] {
            let mut contacts = 0;
            for curve in &zeros.curves {
                let curve = if reversed {
                    curve.reversed().unwrap()
                } else {
                    curve.clone()
                };
                let result = curve.intersect_curve(&probe).unwrap();
                assert!(result.is_complete());
                assert!(result.overlaps().is_empty() && result.parameter_components().is_empty());
                for contact in result.contacts() {
                    let point = contact.point();
                    assert!(
                        point
                            .affine_form(0.into(), 1.into(), 0.into())
                            .compare_to_real(&q(1, 4))
                            .unwrap()
                            .is_eq()
                    );
                    assert!(
                        point
                            .rational_form(cubic.clone(), poly(vec![vec![1.into()]]))
                            .unwrap()
                            .compare_to_real(&Real::zero())
                            .unwrap()
                            .is_eq()
                    );
                    assert!(
                        curve
                            .point_at(&contact.first().parameter().unwrap())
                            .unwrap()
                            .coincides_with(point)
                            .unwrap()
                    );
                    contacts += 1;
                }
            }
            assert_eq!(contacts, 1);
        }
    }
}

/// Homogeneous X=u⁴, Y=v⁵, Z=u+v, W=2 in the frame of a ring torus.
#[cfg(test)]
fn torus_grid() -> (Surface, [BivariatePolynomial; 4]) {
    let torus = Surface::torus(
        Point3::new(0.into(), 0.into(), 0.into()),
        Vector3::x(),
        Vector3::y(),
        Vector3::z(),
        3.into(),
        1.into(),
    )
    .unwrap();
    let x = BivariatePolynomial::new(vec![vec![], vec![], vec![], vec![], vec![1.into()]]);
    let y = BivariatePolynomial::new(vec![vec![
        0.into(),
        0.into(),
        0.into(),
        0.into(),
        0.into(),
        1.into(),
    ]]);
    (
        torus,
        [
            x,
            y,
            tensor::affine_pullback(0.into(), 1.into(), 1.into()).unwrap(),
            tensor::constant_pullback(2.into()).unwrap(),
        ],
    )
}

/// Squaring the shifted norm yields 17 rows of length 21. Both its
/// last row and the last subtraction must succeed before the section
/// can be classified. Retry from the same homogeneous coordinates.
#[cfg(test)]
#[test]
fn torus_pullback_storage() {
    use crate::test_allocation::refuse;
    use std::alloc::Layout;
    let (torus, [x, y, z, w]) = torus_grid();
    let carrier = ImplicitCarrier::from_surface(&torus.data.geometry).unwrap();
    let run = || pullback(carrier, [&x, &y, &z], &w);
    for (layout, skip) in [
        (Layout::array::<Real>(11), 0),
        (Layout::array::<Real>(11), 1),
        (Layout::array::<Vec<Real>>(17), 0),
        (Layout::array::<Real>(21), 16),
        (Layout::array::<Real>(21), 33),
    ] {
        let error = refuse(Some(layout.unwrap()), skip, run).unwrap_err();
        assert_eq!(error, GeometryError::Numeric(hyperreal::Problem::Exhausted));
        assert!(error.is_resource_failure());
        assert!(!error.allows_alternative_proof());
    }
    let result = run().unwrap();
    assert_eq!(result.coefficients.len(), 17);
    assert!(result.coefficients.iter().all(|row| row.len() == 21));
    // (u⁸ + v¹⁰ + (u+v)² + 32)² − 144(u⁸ + v¹⁰).
    let mut expected = vec![vec![0_i32; 21]; 17];
    for (i, j, c) in [
        (0, 0, 1024),
        (8, 0, -80),
        (0, 10, -80),
        (2, 0, 64),
        (1, 1, 128),
        (0, 2, 64),
        (16, 0, 1),
        (8, 10, 2),
        (0, 20, 1),
        (10, 0, 2),
        (9, 1, 4),
        (8, 2, 2),
        (2, 10, 2),
        (1, 11, 4),
        (0, 12, 2),
        (4, 0, 1),
        (3, 1, 4),
        (2, 2, 6),
        (1, 3, 4),
        (0, 4, 1),
    ] {
        expected[i][j] = c;
    }
    for (row, values) in result.coefficients.iter().zip(expected) {
        for (actual, value) in row.iter().zip(values) {
            assert_eq!(actual, &Real::from(value));
        }
    }
}

/// Pin scalar construction and the absence of terminal decisions for
/// the quartic residual under both enclosing planar policies.
#[cfg(all(test, feature = "dispatch-trace"))]
#[test]
fn torus_pullback_dispatch() {
    use hyperreal::dispatch_trace;
    let (torus, [x, y, z, w]) = torus_grid();
    let carrier = ImplicitCarrier::from_surface(&torus.data.geometry).unwrap();
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        dispatch_trace::reset();
        let measured = hypercurve::evaluate_under(policy, || {
            dispatch_trace::with_recording(|| pullback(carrier, [&x, &y, &z], &w))
        });
        let trace = dispatch_trace::take_trace();
        assert_eq!(trace.path_count("real", "constructor", "zero"), 11528);
        assert_eq!(trace.path_count("real", "constructor", "one"), 0);
        assert_eq!(trace.correlation_summary().approximation_events, 0);
        let result = measured.certified().unwrap().unwrap();
        assert_eq!(result.coefficients[8][10], Real::from(2));
    }
}
