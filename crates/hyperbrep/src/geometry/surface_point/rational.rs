//! Rational surface coefficients evaluated in the original joint UV chart.

use super::super::*;
use crate::reservation::geometry_vec;
use hypersolve::BivariatePolynomial;
use hypersolve::bivariate_arithmetic::{bivariate_outer_product, bivariate_scale};
use hypersolve::curve_substitution::{bspline_span_basis_power_basis, write_bernstein_power_basis};

/// Prepared coefficient maps share one checked UV source at the point owner.
/// The immutable surface remains the replay definition; these derived maps
/// carry no independently serialized proof or selected coordinate roots.
#[derive(Debug)]
pub(in crate::geometry) struct RationalSurfacePoint {
    /// Homogeneous X, Y and Z numerators in the original (u,v) coordinates.
    coordinates: [BivariatePolynomial; 3],
    /// Common weight checked at the selected UV before the image is retained.
    weight: BivariatePolynomial,
}

/// Build the homogeneous maps for base + v·direction at a fixed angle.
/// Keep unit weight and propagate any refused coefficient buffer.
fn ruling_coefficients(
    base: Point3,
    direction: &Vector3,
) -> GeometryResult<[BivariatePolynomial; 4]> {
    Ok([
        tensor::affine_pullback(base.x, Real::zero(), direction[0].clone())?,
        tensor::affine_pullback(base.y, Real::zero(), direction[1].clone())?,
        tensor::affine_pullback(base.z, Real::zero(), direction[2].clone())?,
        tensor::constant_pullback(Real::one())?,
    ])
}

impl RationalSurfacePoint {
    /// Form both quotient-rule partials of a tensor chart at the original
    /// joint UV. A ruling fixes the angle, so its maps cannot
    /// supply this derivative. Each component
    /// has denominator W². At a knot the polynomials differentiate the selected span.
    /// Each partial moves its squared weight into the last form. Refusal
    /// of any derivative, product, difference or denominator copy prevents
    /// publication of both partials.
    #[inline(always)]
    pub(in crate::geometry) fn partials(
        &self,
        uv: &hypercurve::CurvePoint2,
    ) -> GeometryResult<SurfacePartials> {
        let partial = |axis| -> GeometryResult<GeometricVector3> {
            let weight_derivative = self.weight.partial_derivative(axis)?;
            let denominator = self.weight.product(&self.weight)?;
            let numerator = |i: usize| {
                let coordinate = &self.coordinates[i];
                coordinate
                    .partial_derivative(axis)?
                    .product(&self.weight)?
                    .difference(&coordinate.product(&weight_derivative)?)
            };
            GeometricVector3::from_forms([
                uv.rational_form(numerator(0)?, tensor::copy_pullback(&denominator)?)?,
                uv.rational_form(numerator(1)?, tensor::copy_pullback(&denominator)?)?,
                uv.rational_form(numerator(2)?, denominator)?,
            ])
        };
        Ok(SurfacePartials {
            u: partial(hypersolve::CurveResultantParameter::First)?,
            v: partial(hypersolve::CurveResultantParameter::Second)?,
        })
    }

    /// Prepare the homogeneous maps for a rational Bézier tensor, a selected
    /// NURBS span pair, an extrusion of a line or rational profile, or a
    /// cylinder or cone at the supplied scalar angle. On that ruling the three
    /// coordinates are affine in the distance parameter with unit weight. The
    /// caller checks the surface domain. Knot selections and the original
    /// weight must be decidable at this UV before a finite image can be retained.
    /// A refused local basis, sweep or weight copy discards all four maps.
    pub(in crate::geometry) fn new(
        surface: &Surface,
        uv: &hypercurve::CurvePoint2,
    ) -> GeometryResult<Self> {
        let coefficients = match &surface.data.geometry {
            SurfaceGeometry::RationalBezier(surface) => {
                tensor_coefficients(surface.homogeneous_controls()?)?
            }
            SurfaceGeometry::Nurbs(surface) => {
                let u_span = selected_span(
                    uv,
                    0,
                    &surface.u_knots,
                    surface.u_degree,
                    surface.control_points[0].len(),
                )?;
                let v_span = selected_span(
                    uv,
                    1,
                    &surface.v_knots,
                    surface.v_degree,
                    surface.control_points.len(),
                )?;
                nurbs_span_coefficients(surface, u_span, v_span)?
            }
            SurfaceGeometry::Cylinder(cylinder) => {
                let base =
                    surface.evaluate_real(&Point2::new(super::ruling_angle(uv)?, Real::zero()))?;
                ruling_coefficients(base, &cylinder.frame.z)?
            }
            SurfaceGeometry::Cone(cone) => {
                let pair = surface.cone_unit_partials(uv)?;
                ruling_coefficients(cone.apex.clone(), pair.v.require_coordinates()?)?
            }
            SurfaceGeometry::Extrusion(surface) => extrusion_coefficients(surface, uv)?,
            _ => return Err(GeometryError::UnsupportedSelectedEvaluation),
        };
        let [x, y, z, weight] = coefficients;
        // Check the original weight at this joint UV before retaining a finite image.
        uv.rational_form(
            BivariatePolynomial::new(Vec::new()),
            tensor::copy_pullback(&weight)?,
        )?;
        Ok(Self {
            coordinates: [x, y, z],
            weight,
        })
    }

    /// Form a Cartesian component at the original UV by dividing the selected
    /// numerator by W. The spatial axis index must be in `0..3`.
    pub(in crate::geometry) fn coordinate(
        &self,
        uv: &hypercurve::CurvePoint2,
        axis: usize,
    ) -> GeometryResult<hypercurve::CurvePointRationalForm2> {
        Ok(uv.rational_form(
            tensor::copy_pullback(&self.coordinates[axis])?,
            tensor::copy_pullback(&self.weight)?,
        )?)
    }

    /// Combine all three homogeneous numerators before dividing by the common
    /// weight, retaining the joint UV when evaluating the dot product.
    pub(in crate::geometry) fn linear_form(
        &self,
        uv: &hypercurve::CurvePoint2,
        direction: &Vector3,
    ) -> GeometryResult<hypercurve::CurvePointRationalForm2> {
        let numerator = tensor::projection(&self.coordinates, direction)?;
        Ok(uv.rational_form(numerator, tensor::copy_pullback(&self.weight)?)?)
    }
}

/// Expand one positive-length native knot cell into homogeneous X, Y, Z and W
/// in the original knot coordinates. Both indices identify active spans.
/// Scale a checked basis copy for each spatial numerator, then consume
/// the original basis for W. Refused span tables retain the solver's
/// substitution status. Refused separable products, copies and sums
/// return numeric exhaustion before any component is published.
pub(in crate::geometry) fn nurbs_span_coefficients(
    surface: &NurbsSurface,
    u_span: usize,
    v_span: usize,
) -> GeometryResult<[BivariatePolynomial; 4]> {
    let u_basis = span_basis(&surface.u_knots, surface.u_degree, u_span)?;
    let v_basis = span_basis(&surface.v_knots, surface.v_degree, v_span)?;
    let mut coefficients = std::array::from_fn(|_| BivariatePolynomial::new(Vec::new()));
    for (j, v) in v_basis.iter().enumerate() {
        for (i, u) in u_basis.iter().enumerate() {
            let basis = bivariate_outer_product(u, v)?;
            let point = &surface.homogeneous_controls()?[v_span - surface.v_degree + j]
                [u_span - surface.u_degree + i];
            for (component, coefficient) in coefficients[..3].iter_mut().enumerate() {
                *coefficient = coefficient.sum(&bivariate_scale(
                    tensor::copy_pullback(&basis)?,
                    &homogeneous_component(point, component),
                ))?;
            }
            coefficients[3] = coefficients[3].sum(&bivariate_scale(basis, &point.w))?;
        }
    }
    Ok(coefficients)
}

/// Convert the validated rectangular Bézier net to power-basis X, Y, Z and W
/// maps. Every coefficient grid uses the u exponent first and the v exponent second.
/// Reuse one line of scratch and the row table across all four components.
/// Reserve the u power rows once. Each column expansion in v owns
/// its final coefficient vector. A refused row or column discards
/// the expansion before any of the four maps is returned.
pub(in crate::geometry) fn tensor_coefficients(
    grid: &[Vec<HomogeneousPoint3>],
) -> GeometryResult<[BivariatePolynomial; 4]> {
    let mut line = reserved_geometry_buffer(grid.len().max(grid[0].len()))?;
    let mut rows = crate::reservation::collect_geometry(
        grid.iter().map(|row| reserved_geometry_buffer(row.len())),
    )?;
    let mut maps = std::array::from_fn(|_| BivariatePolynomial::new(Vec::new()));
    for (component, map) in maps.iter_mut().enumerate() {
        for (row, powers) in grid.iter().zip(&mut rows) {
            line.clear();
            line.extend(
                row.iter()
                    .map(|point| homogeneous_component(point, component)),
            );
            write_bernstein_power_basis(&line, powers)?;
        }
        // Equal u powers from each row now give the controls in v.
        let coefficients = crate::reservation::collect_geometry((0..rows[0].len()).map(|i| {
            line.clear();
            line.extend(rows.iter().map(|row| row[i].clone()));
            bernstein_power_series(&line)
        }))?;
        *map = BivariatePolynomial::new(coefficients);
    }
    Ok(maps)
}

/// Clone the requested homogeneous component in X, Y, Z, W order for indices in `0..4`.
fn homogeneous_component(point: &HomogeneousPoint3, component: usize) -> Real {
    match component {
        0 => point.x.clone(),
        1 => point.y.clone(),
        2 => point.z.clone(),
        _ => point.w.clone(),
    }
}

/// Select the positive-length knot span containing u (axis zero) or v (axis one).
/// Internal knots belong to the span on their right. The final clamped endpoint
/// belongs to the last span. Check for a prior denial before sending
/// a coordinate to a planar comparison that retains only its reason.
fn selected_span(
    uv: &hypercurve::CurvePoint2,
    axis: usize,
    knots: &[Real],
    degree: usize,
    count: usize,
) -> GeometryResult<usize> {
    if let Some(receipt) = hypersolve::work_budget::exhaustion() {
        return Err(GeometryError::WorkBudget(receipt));
    }
    let coordinate = uv.affine_form(
        Real::from(u8::from(axis == 0)),
        Real::from(u8::from(axis == 1)),
        Real::zero(),
    );
    for span in degree..count {
        if decided_order(compare_reals(
            &knots[span],
            &knots[span + 1],
            crate::STRICT_PREDICATES,
        ))? != Ordering::Less
        {
            continue;
        }
        if coordinate.compare_to_real(&knots[span])? != Ordering::Less {
            let upper = coordinate.compare_to_real(&knots[span + 1])?;
            if upper == Ordering::Less || (span == count - 1 && upper == Ordering::Equal) {
                return Ok(span);
            }
        }
    }
    Err(GeometryError::SurfaceParameterOutsideDomain)
}

/// Expand the selected span in original knot coordinates using a sign-refinement
/// floor of −512. Recover the shared work receipt for a stopped basis
/// expansion and retain the solver status for a knot or storage failure.
fn span_basis(knots: &[Real], degree: usize, span: usize) -> GeometryResult<Vec<Vec<Real>>> {
    bspline_span_basis_power_basis(knots, degree, span, -512).map_err(|status| {
        if status == hypersolve::BsplineKnotSpanSubstitutionStatus::BudgetExhausted
            && let Some(receipt) = hypersolve::work_budget::exhaustion()
        {
            return GeometryError::WorkBudget(receipt);
        }
        GeometryError::SplineBasisSubstitution(status)
    })
}

/// Lift the homogeneous profile in u by v·W(u) times the sweep
/// direction. Finish the temporary profile and displacement tables
/// before performing the joint weight test in the caller. A refused
/// lift, displacement product or sum discards all four coordinates.
#[inline(never)]
fn extrusion_coefficients(
    surface: &ExtrusionSurface,
    uv: &hypercurve::CurvePoint2,
) -> GeometryResult<[BivariatePolynomial; 4]> {
    let profile = profile_coefficients(&surface.profile, uv)?;
    let lift = |p: Vec<Real>| bivariate_outer_product(&p, &[Real::one()]);
    let [x, y, z, w] = profile;
    let mut coefficients = [lift(x)?, lift(y)?, lift(z)?, lift(w)?];
    for i in 0..3 {
        let direction = &surface.direction[i];
        let displacement =
            coefficients[3].product(&BivariatePolynomial::new(geometry_vec([geometry_vec(
                [Real::zero(), direction.clone()],
            )?])?))?;
        coefficients[i] = coefficients[i].sum(&displacement)?;
    }
    Ok(coefficients)
}

/// Expand a line, rational Bézier or selected NURBS profile in u for extrusion.
/// Return the four homogeneous power series. Other profile families report
/// unsupported selected evaluation. At internal knots use the span on
/// the right. Preserve high zeros when combining the active controls.
/// A refused basis, scaled term or component sum discards all four series.
fn profile_coefficients(
    curve: &Curve3,
    uv: &hypercurve::CurvePoint2,
) -> GeometryResult<[Vec<Real>; 4]> {
    match &curve.data.geometry {
        CurveGeometry3::Line(line) => Ok([
            geometry_vec([line.start.x.clone(), &line.end.x - &line.start.x])?,
            geometry_vec([line.start.y.clone(), &line.end.y - &line.start.y])?,
            geometry_vec([line.start.z.clone(), &line.end.z - &line.start.z])?,
            geometry_vec([Real::one()])?,
        ]),
        CurveGeometry3::RationalBezier(curve) => {
            let controls = curve.homogeneous_controls()?;
            let mut coefficients = reserved_geometry_buffer(controls.len())?;
            let mut maps = std::array::from_fn(|_| Vec::new());
            for (component, map) in maps.iter_mut().enumerate() {
                coefficients.clear();
                coefficients.extend(
                    controls
                        .iter()
                        .map(|point| homogeneous_component(point, component)),
                );
                *map = bernstein_power_series(&coefficients)?;
            }
            Ok(maps)
        }
        CurveGeometry3::Nurbs(curve) => {
            let span = selected_span(
                uv,
                0,
                &curve.knots,
                curve.degree,
                curve.control_points.len(),
            )?;
            let basis = span_basis(&curve.knots, curve.degree, span)?;
            let controls = curve.homogeneous_controls()?;
            let mut maps = std::array::from_fn(|_| Vec::new());
            for (component, map) in maps.iter_mut().enumerate() {
                for (i, polynomial) in basis.iter().enumerate() {
                    let control = &controls[span - curve.degree + i];
                    *map = hypersolve::bivariate_arithmetic::polynomial_add_scaled(
                        map,
                        polynomial,
                        &homogeneous_component(control, component),
                    )?;
                }
            }
            Ok(maps)
        }
        _ => Err(GeometryError::UnsupportedSelectedEvaluation),
    }
}

/// The two-by-three control grid represents (2u, v, 2uv). Exercise
/// each scratch row and all twelve final columns, including the last
/// weight coefficient. A retry must preserve both axis orders.
#[cfg(test)]
#[test]
fn tensor_power_storage_retry() {
    let grid = (0..2)
        .map(|j| {
            (0..3)
                .map(|i| HomogeneousPoint3 {
                    x: Real::from(i),
                    y: Real::from(j),
                    z: Real::from(i * j),
                    w: Real::one(),
                })
                .collect::<Vec<_>>()
        })
        .collect::<Vec<_>>();
    let run = || tensor_coefficients(&grid);
    for (len, count) in [(3, 3), (2, 12)] {
        for skip in 0..count {
            assert_eq!(
                crate::reservation::with_refused_layout::<Real, _>(Some(len), skip, run)
                    .unwrap_err(),
                GeometryError::Numeric(hyperreal::Problem::Exhausted)
            );
        }
    }
    for (map, (u, v, value)) in
        run()
            .unwrap()
            .iter()
            .zip([(1, 0, 2), (0, 1, 1), (1, 1, 2), (0, 0, 1)])
    {
        let mut expected = vec![vec![Real::zero(); 2]; 3];
        expected[u][v] = Real::from(value);
        assert_eq!(map.coefficients, expected);
    }
}

/// A quadratic profile has X=2u, Y=2u(1−u), Z=0 and W=1.
/// Refusal of any component must stop the full homogeneous expansion.
#[cfg(test)]
#[test]
fn profile_power_storage_retry() {
    let profile = Curve3::rational_bezier(
        vec![
            Point3::new(0.into(), 0.into(), 0.into()),
            Point3::new(1.into(), 1.into(), 0.into()),
            Point3::new(2.into(), 0.into(), 0.into()),
        ],
        vec![Real::one(); 3],
    )
    .unwrap();
    let uv = CurvePoint2::from_values(0, 0).into();
    let run = || profile_coefficients(&profile, &uv);
    for skip in 0..5 {
        assert_eq!(
            crate::reservation::with_refused_layout::<Real, _>(Some(3), skip, run).unwrap_err(),
            GeometryError::Numeric(hyperreal::Problem::Exhausted)
        );
    }
    for (map, expected) in run()
        .unwrap()
        .iter()
        .zip([[0, 2, 0], [0, 2, -2], [0, 0, 0], [1, 0, 0]])
    {
        assert_eq!(map.as_slice(), expected.map(Real::from));
    }
}

/// For (u,v,u+v)/(1+u+v⁵), W² needs three rows of length eleven.
/// Refuse both ends of that grid, then check the two derivatives
/// independently at (1,1) where W=3, Wᵤ=1 and Wᵥ=5.
#[cfg(test)]
#[test]
fn tensor_partial_storage() {
    let surface = RationalSurfacePoint {
        coordinates: [
            tensor::u_pullback().unwrap(),
            tensor::v_pullback().unwrap(),
            tensor::affine_pullback(0.into(), 1.into(), 1.into()).unwrap(),
        ],
        weight: BivariatePolynomial::new(vec![
            vec![1.into(), 0.into(), 0.into(), 0.into(), 0.into(), 1.into()],
            vec![1.into()],
        ]),
    };
    let uv = CurvePoint2::from_values(1, 1).into();
    let layout = std::alloc::Layout::array::<Real>(11).unwrap();
    let run = || surface.partials(&uv);
    for skip in [0, 2] {
        assert!(matches!(
            crate::test_allocation::refuse(Some(layout), skip, run),
            Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        ));
    }
    let partials = run().unwrap();
    for (derivative, expected) in [(&partials.u, [2, -1, 1]), (&partials.v, [-5, -2, -7])] {
        for (axis, value) in [Vector3::x(), Vector3::y(), Vector3::z()]
            .iter()
            .zip(expected)
        {
            assert_eq!(
                derivative
                    .compare_linear_form(axis, &(Real::from(value) / Real::from(9)).unwrap())
                    .unwrap(),
                Ordering::Equal
            );
        }
    }
}

/// A quartic profile and a ruled tensor on `[2,3]` with x=4(u−2).
/// The extrusion has z=0 and the tensor has z=xv.
#[cfg(test)]
fn profile_patch() -> (Surface, Surface) {
    let row = |j: i32| {
        (0..=4)
            .map(|i: i32| Point3::new(i.into(), j.into(), (i * j).into()))
            .collect::<Vec<_>>()
    };
    let knots = || [2, 2, 2, 2, 2, 3, 3, 3, 3, 3].map(Real::from).to_vec();
    let profile = Curve3::nurbs(4, row(0), vec![Real::one(); 5], knots()).unwrap();
    let wall = Surface::extrusion(profile, Vector3::y()).unwrap();
    let patch = Surface::nurbs(
        4,
        1,
        vec![row(0), row(1)],
        vec![vec![Real::one(); 5]; 2],
        knots(),
        [0, 0, 1, 1].map(Real::from).to_vec(),
    )
    .unwrap();
    (wall, patch)
}

/// Preserve a prior promotion denial through the native span and both
/// surface paths. Retry the same patch and profile outside the denied scope.
#[cfg(test)]
#[test]
fn native_spline_budget() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
    let (wall, patch) = profile_patch();
    let SurfaceGeometry::Extrusion(wall) = &wall.data.geometry else {
        panic!()
    };
    let SurfaceGeometry::Nurbs(patch) = &patch.data.geometry else {
        panic!()
    };
    let uv = CurvePoint2::from_values(2, 0).into();
    let tensor = || nurbs_span_coefficients(patch, 4, 1);
    let sweep = || extrusion_coefficients(wall, &uv);
    let blocked = GeometryError::SplineBasisSubstitution(
        hypersolve::BsplineKnotSpanSubstitutionStatus::BudgetExhausted,
    );
    assert!(blocked.is_resource_failure());
    assert!(!blocked.allows_alternative_proof());
    let denied = with_budget(WorkBudget::ZERO, || {
        let receipt = consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
        assert_eq!(tensor().unwrap_err(), GeometryError::WorkBudget(receipt));
        assert_eq!(sweep().unwrap_err(), GeometryError::WorkBudget(receipt));
    });
    assert_eq!(
        denied.result.unwrap_err().kind(),
        WorkKind::AlgebraicPromotion
    );
    assert_eq!(tensor().unwrap()[2].coefficients[1][1], Real::from(4));
    assert_eq!(sweep().unwrap()[0].coefficients[0][0], Real::from(-8));
}

/// Withhold the last basis table, first and last control products,
/// and both ends of profile accumulation. Reuse the same native sources
/// for a joint evaluation at u=5/2, v=1 after every failed construction.
#[cfg(test)]
#[test]
fn native_spline_storage() {
    use crate::test_allocation::refuse;
    use hypersolve::BsplineKnotSpanSubstitutionStatus::StorageUnavailable;
    use std::alloc::Layout;
    let (wall, patch) = profile_patch();
    let SurfaceGeometry::Extrusion(extrusion) = &wall.data.geometry else {
        panic!()
    };
    let SurfaceGeometry::Nurbs(surface) = &patch.data.geometry else {
        panic!()
    };
    let uv = CurvePoint2::from_values((Real::from(5) / Real::from(2)).unwrap(), 1).into();
    let tensor = || nurbs_span_coefficients(surface, 4, 1);
    let sweep = || extrusion_coefficients(extrusion, &uv);
    let table = Some(Layout::array::<Vec<Real>>(5).unwrap());
    let row = Some(Layout::array::<Real>(5).unwrap());
    let basis = GeometryError::SplineBasisSubstitution(StorageUnavailable);
    let numeric = GeometryError::Numeric(hyperreal::Problem::Exhausted);
    assert!(basis.is_resource_failure());
    assert!(!basis.allows_alternative_proof());
    assert_eq!(refuse(table, 0, tensor).unwrap_err(), basis);
    for skip in [0, 1, 2, 19] {
        assert_eq!(refuse(row, skip, tensor).unwrap_err(), basis);
    }
    // Per control there is one grid, three copies and four sums.
    for skip in [1, 1 + 9 * 8] {
        assert_eq!(refuse(table, skip, tensor).unwrap_err(), numeric);
    }
    // Four basis functions of lower degree feed the twenty quartic
    // rows. Each of four profile coordinates needs five scales and sums.
    for skip in [20, 59] {
        assert_eq!(refuse(row, skip, sweep).unwrap_err(), numeric);
    }
    for skip in [1, 4] {
        assert_eq!(refuse(table, skip, sweep).unwrap_err(), numeric);
    }
    for (source, expected_z) in [(&wall, 0), (&patch, 2)] {
        let image = RationalSurfacePoint::new(source, &uv).unwrap();
        for (axis, expected) in [2, 1, expected_z].into_iter().enumerate() {
            assert_eq!(
                image
                    .coordinate(&uv, axis)
                    .unwrap()
                    .compare_to_real(&Real::from(expected))
                    .unwrap(),
                Ordering::Equal
            );
        }
        let partials = image.partials(&uv).unwrap();
        assert_eq!(
            partials
                .v
                .compare_linear_form(&Vector3::z(), &Real::from(expected_z))
                .unwrap(),
            Ordering::Equal
        );
    }
}

/// Count scalar construction for the complete quartic patch and extrusion,
/// including both knot scans and selection of the native profile span.
#[cfg(all(test, feature = "dispatch-trace"))]
#[test]
fn native_spline_dispatch() {
    use hyperreal::dispatch_trace;
    let (wall, patch) = profile_patch();
    let SurfaceGeometry::Extrusion(wall) = &wall.data.geometry else {
        panic!()
    };
    let SurfaceGeometry::Nurbs(patch) = &patch.data.geometry else {
        panic!()
    };
    let uv = CurvePoint2::from_values(2, 0).into();
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        dispatch_trace::reset();
        let out = hypercurve::evaluate_under(policy, || {
            dispatch_trace::with_recording(|| {
                (
                    nurbs_span_coefficients(patch, 4, 1).unwrap(),
                    extrusion_coefficients(wall, &uv).unwrap(),
                )
            })
        });
        let trace = dispatch_trace::take_trace();
        let (tensor, sweep) = out.certified().unwrap();
        assert_eq!(trace.path_count("real", "constructor", "zero"), 741);
        assert_eq!(trace.path_count("real", "constructor", "one"), 71);
        assert_eq!(trace.correlation_summary().approximation_events, 0);
        assert_eq!(tensor[2].coefficients[1][1], Real::from(4));
        assert_eq!(sweep[0].coefficients[0][0], Real::from(-8));
    }
}
