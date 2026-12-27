//! Weighted tensor controls and exact restriction to a coordinate line.
//!
//! Rows follow v and columns follow u. The surface owns the immutable
//! homogeneous grid. A failed cold build publishes no partial rows.

use super::*;
use crate::reservation::{geometry_vec, reserved_geometry_buffer};
use hypersolve::BivariatePolynomial;

/// Borrow the Cartesian controls and weights of a unit-square tensor
/// together. Both arrays have the same rectangular shape.
pub(crate) struct BezierSurfaceNet<'a> {
    /// Controls ordered by v row and then u column.
    pub(crate) controls: &'a [Vec<Point3>],
    /// Positive denominator coefficients in control order.
    pub(crate) weights: &'a [Vec<Real>],
}

impl Surface {
    /// Inspect a Bézier wall without materializing an owned interchange
    /// record. Other carriers, including splines, have different chart rules.
    pub(crate) fn bezier_surface_net(&self) -> Option<BezierSurfaceNet<'_>> {
        let SurfaceGeometry::RationalBezier(patch) = &self.data.geometry else {
            return None;
        };
        Some(BezierSurfaceNet {
            controls: &patch.control_points,
            weights: &patch.weights,
        })
    }
}

/// Give both endpoints of each ruling the same positive weight so
/// interpolation across the row is affine. A failed row or outer
/// reservation discards all earlier rows.
pub(crate) fn duplicated_tensor_weights(weights: &[Real]) -> GeometryResult<Vec<Vec<Real>>> {
    crate::reservation::collect_geometry(
        weights
            .iter()
            .map(|weight| geometry_vec([weight.clone(), weight.clone()])),
    )
}

/// Weight an already validated rectangular net in row order. Keep this
/// independent of publication so interval preparation can use a private grid.
pub(super) fn weighted_grid(
    points: &[Vec<Point3>],
    weights: &[Vec<Real>],
) -> GeometryResult<Vec<Vec<HomogeneousPoint3>>> {
    let mut grid = reserved_geometry_buffer(points.len())?;
    for (points, weights) in points.iter().zip(weights) {
        grid.push(weighted_controls(points, weights)?);
    }
    Ok(grid)
}

/// Read a complete net or publish the first successful cold computation.
/// Concurrent readers may duplicate work. A failed attempt can use a
/// concurrently published grid without retaining its own failure.
fn cached_grid<'a>(
    cache: &'a OnceLock<Vec<Vec<HomogeneousPoint3>>>,
    points: &[Vec<Point3>],
    weights: &[Vec<Real>],
) -> GeometryResult<&'a [Vec<HomogeneousPoint3>]> {
    crate::cache::get_or_try_init(cache, || weighted_grid(points, weights)).map(Vec::as_slice)
}

impl RationalBezierSurface {
    /// Borrow the positive-weight Bernstein grid, propagating storage failure.
    pub(super) fn homogeneous_controls(&self) -> GeometryResult<&[Vec<HomogeneousPoint3>]> {
        cached_grid(
            &self.homogeneous_controls,
            &self.control_points,
            &self.weights,
        )
    }
}

impl NurbsSurface {
    /// Borrow the positive-weight spline grid in authored control order.
    /// The grid is shared across knot spans and failed reservations can be retried.
    pub(super) fn homogeneous_controls(&self) -> GeometryResult<&[Vec<HomogeneousPoint3>]> {
        cached_grid(
            &self.homogeneous_controls,
            &self.control_points,
            &self.weights,
        )
    }
}

impl Surface {
    /// Borrow the four row-major corners of a bilinear Bézier patch.
    /// Construction already proved a rectangular net and positive weights.
    /// Equal weights cancel from the interpolation. Other carriers, sizes
    /// and unequal weights decline this test. Unresolved comparisons propagate.
    pub(crate) fn bilinear_corners(&self) -> GeometryResult<Option<[&Point3; 4]>> {
        let SurfaceGeometry::RationalBezier(patch) = &self.data.geometry else {
            return Ok(None);
        };
        let points = &patch.control_points;
        if points.len() != 2 || points[0].len() != 2 {
            return Ok(None);
        }
        let first = &patch.weights[0][0];
        for weight in patch.weights.iter().flatten().skip(1) {
            if decided_order(compare_reals(weight, first, crate::STRICT_PREDICATES))?
                != Ordering::Equal
            {
                return Ok(None);
            }
        }
        Ok(Some([
            &points[0][0],
            &points[0][1],
            &points[1][0],
            &points[1][1],
        ]))
    }

    /// Extract an exact tensor-product iso-curve. [`SurfaceIsoAxis::U`]
    /// varies u at fixed v. [`SurfaceIsoAxis::V`] varies v at fixed u.
    ///
    /// The constant must lie in the closed domain of the fixed axis.
    /// For a rational Bézier patch, de Casteljau collapses that axis on
    /// the unit square. For a NURBS patch, de Boor uses the right span at
    /// an interior knot and the last span at the upper endpoint. The
    /// result keeps the varying degree, weights from homogeneous contraction
    /// and the full native knot vector. Singular images can be constant.
    ///
    /// Other families return [`GeometryError::UnsupportedSubdivision`].
    /// An out-of-domain constant returns [`GeometryError::ParameterOutsideDomain`].
    /// Span selection, projection and curve validation failures propagate.
    /// Refused grid, contraction, control or knot buffers report numeric
    /// exhaustion. A complete grid can survive a later failure. Scalar
    /// operations and shared handles have separate allocation costs.
    pub fn iso_curve(&self, axis: SurfaceIsoAxis, constant: &Real) -> GeometryResult<Curve3> {
        crate::context::strict(|| match &self.data.geometry {
            SurfaceGeometry::RationalBezier(surface) => {
                if !ParameterDomain::unit().contains(constant)? {
                    return Err(GeometryError::ParameterOutsideDomain);
                }
                let grid = surface.homogeneous_controls()?;
                let (count, width) = match axis {
                    SurfaceIsoAxis::U => (grid[0].len(), grid.len()),
                    SurfaceIsoAxis::V => (grid.len(), grid[0].len()),
                };
                let mut controls = reserved_geometry_buffer(count)?;
                let mut level = reserved_geometry_buffer(width)?;
                for i in 0..count {
                    match axis {
                        SurfaceIsoAxis::U => level.extend(grid.iter().map(|row| row[i].clone())),
                        SurfaceIsoAxis::V => level.extend_from_slice(&grid[i]),
                    }
                    controls.push(
                        reduce_homogeneous_bezier(&mut level, constant)
                            .ok_or(GeometryError::InvalidControlNetShape)?,
                    );
                }
                // Release the workspace before allocating the projected controls.
                drop(level);
                rational_bezier_from_homogeneous(controls, None)
            }
            SurfaceGeometry::Nurbs(surface) => {
                let (fixed, degree, knots, count) = match axis {
                    SurfaceIsoAxis::U => (
                        &self.data.domain.v,
                        surface.v_degree,
                        &surface.v_knots,
                        surface.control_points.len(),
                    ),
                    SurfaceIsoAxis::V => (
                        &self.data.domain.u,
                        surface.u_degree,
                        &surface.u_knots,
                        surface.control_points[0].len(),
                    ),
                };
                let SurfaceParameterDomain::Closed(domain) = fixed else {
                    return Err(GeometryError::InvalidParameterDomain);
                };
                if !domain.contains_real(constant)? {
                    return Err(GeometryError::ParameterOutsideDomain);
                }
                let span = find_span(
                    constant,
                    &domain.represented_domain()?,
                    degree,
                    count,
                    knots,
                )?;
                let grid = surface.homogeneous_controls()?;
                let (varying_degree, varying_knots, count) = match axis {
                    SurfaceIsoAxis::U => (surface.u_degree, &surface.u_knots, grid[0].len()),
                    SurfaceIsoAxis::V => (surface.v_degree, &surface.v_knots, grid.len()),
                };
                // Translate varying and fixed basis indices to the grid's (v, u) order.
                let control = |varying: usize, fixed: usize| match axis {
                    SurfaceIsoAxis::U => &grid[fixed][varying],
                    SurfaceIsoAxis::V => &grid[varying][fixed],
                };
                let mut controls = reserved_geometry_buffer(count)?;
                for i in 0..count {
                    // Keep the same first-order jet as native evaluation, even
                    // though only its value contributes to the output curve.
                    let mut jets = evaluate_homogeneous_de_boor_jets(
                        |j| control(i, j),
                        knots,
                        degree,
                        span,
                        constant,
                        1,
                    )?;
                    controls.push(jets.swap_remove(0));
                }
                nurbs_from_homogeneous(varying_degree, controls, copy_slice(varying_knots)?)
            }
            _ => Err(GeometryError::UnsupportedSubdivision),
        })
    }
}

/// Preserve row order and lengths in an owned net. Check both the outer
/// list and every row, discarding the entire copy if a reservation fails.
pub(crate) fn copy_net<T: Clone>(rows: &[Vec<T>]) -> GeometryResult<Vec<Vec<T>>> {
    let mut net = reserved_geometry_buffer(rows.len())?;
    for row in rows {
        net.push(copy_slice(row)?);
    }
    Ok(net)
}

/// Make an owned argument for the consuming polynomial operations.
/// Preserve the ragged coefficient grid and propagate row or table refusal.
pub(super) fn copy_pullback(source: &BivariatePolynomial) -> GeometryResult<BivariatePolynomial> {
    Ok(BivariatePolynomial::new(copy_net(&source.coefficients)?))
}

/// Single coefficient for a constant numerator or a unit denominator.
/// Reserve the row and its owning table before constructing the polynomial.
pub(super) fn constant_pullback(value: Real) -> GeometryResult<BivariatePolynomial> {
    Ok(BivariatePolynomial::new(geometry_vec([geometry_vec([
        value,
    ])?])?))
}

/// Encode constant + u_scale·u + v_scale·v in ascending powers of u.
/// The two rows have distinct lengths. Refuse either without publishing a map.
pub(super) fn affine_pullback(
    constant: Real,
    u_scale: Real,
    v_scale: Real,
) -> GeometryResult<BivariatePolynomial> {
    Ok(BivariatePolynomial::new(geometry_vec([
        geometry_vec([constant, v_scale])?,
        geometry_vec([u_scale])?,
    ])?))
}

/// The chart coordinate u with an empty degree-zero row.
pub(super) fn u_pullback() -> GeometryResult<BivariatePolynomial> {
    Ok(BivariatePolynomial::new(geometry_vec([
        Vec::new(),
        geometry_vec([Real::one()])?,
    ])?))
}

/// The chart coordinate v in the degree-zero row of u.
pub(super) fn v_pullback() -> GeometryResult<BivariatePolynomial> {
    Ok(BivariatePolynomial::new(geometry_vec([geometry_vec([
        Real::zero(),
        Real::one(),
    ])?])?))
}

/// Homogeneous displacement X−pW in each spatial coordinate. The same
/// positive denominator W serves both graph frames and inverse queries.
/// Return the three numerators and the unmodified weight. Discard the
/// original coordinate grids before the caller starts the topology query.
/// A refused weight copy or difference grid discards all three numerators.
pub(super) fn displacement(
    patch: &RationalBezierSurface,
    point: &Point3,
) -> GeometryResult<([BivariatePolynomial; 3], BivariatePolynomial)> {
    let [x, y, z, weight] = surface_point::tensor_coefficients(patch.homogeneous_controls()?)?;
    Ok((displaced_coordinates([&x, &y, &z], &weight, point)?, weight))
}

/// Subtract the homogeneous origin from each coordinate in X, Y, Z
/// order. Section queries can retain the original power basis for
/// projection proofs. Both the weight copy and the difference grid can fail before publication.
pub(super) fn displaced_coordinates(
    [x, y, z]: [&BivariatePolynomial; 3],
    weight: &BivariatePolynomial,
    point: &Point3,
) -> GeometryResult<[BivariatePolynomial; 3]> {
    use hypersolve::bivariate_arithmetic::bivariate_scale;
    let shift = |coordinate: &BivariatePolynomial, offset: &Real| -> GeometryResult<_> {
        Ok(coordinate.difference(&bivariate_scale(copy_pullback(weight)?, offset))?)
    };
    Ok([
        shift(x, &point.x)?,
        shift(y, &point.y)?,
        shift(z, &point.z)?,
    ])
}

/// Contract the three homogeneous numerators with a spatial direction.
/// Visit X, Y, Z in order. A refused component copy or sum grid
/// discards the partial projection.
pub(super) fn projection(
    coordinates: &[BivariatePolynomial; 3],
    direction: &Vector3,
) -> GeometryResult<BivariatePolynomial> {
    use hypersolve::bivariate_arithmetic::bivariate_scale;
    let mut sum = BivariatePolynomial::new(Vec::new());
    for (i, component) in coordinates.iter().enumerate() {
        sum = sum.sum(&bivariate_scale(copy_pullback(component)?, &direction[i]))?;
    }
    Ok(sum)
}

/// Signed Jacobian determinant of two polynomials in the same UV chart.
/// For a pair of contact equations this tests transversality. For frame
/// numerators with a constant common denominator the caller must still
/// divide by the square of that scale. This does not differentiate a
/// rational denominator. A refused derivative, product or difference
/// cannot establish tangency or a degenerate frame.
pub(super) fn jacobian(
    a: &BivariatePolynomial,
    b: &BivariatePolynomial,
) -> GeometryResult<BivariatePolynomial> {
    use hypersolve::CurveResultantParameter::{First, Second};
    let positive = a
        .partial_derivative(First)?
        .product(&b.partial_derivative(Second)?)?;
    let negative = a
        .partial_derivative(Second)?
        .product(&b.partial_derivative(First)?)?;
    Ok(positive.difference(&negative)?)
}

/// Prepare the constant one once for a sequence of exact zero tests.
/// Each test supplies the numerator and unit denominator in the joint
/// UV field. Propagate storage and predicate failures.
pub(super) fn pullback_zero_test()
-> impl Fn(&hypercurve::CurvePoint2, &BivariatePolynomial) -> GeometryResult<bool> {
    let unit = Real::one();
    move |uv, polynomial| {
        let numerator = copy_pullback(polynomial)?;
        let denominator = constant_pullback(unit.clone())?;
        Ok(uv
            .rational_form(numerator, denominator)?
            .compare_to_real(&Real::zero())?
            == Ordering::Equal)
    }
}

/// Take the first row or column of a validated translation net.
/// The varying axis supplies the degree and full knot vector for a
/// spline. Propagate storage and curve validation errors before clipping.
pub(super) fn profile(
    points: &[Vec<Point3>],
    weights: &[Vec<Real>],
    axis: TensorAxis,
    spline: Option<&NurbsSurface>,
) -> GeometryResult<Curve3> {
    boundary(points, weights, axis, 0, spline)
}

impl Surface {
    /// Extract the four perimeter curves of a validated tensor net in
    /// bottom, right, top, left order. Bernstein endpoints and clamped
    /// B-spline endpoints select one complete row or column directly.
    /// Keep increasing native parameter order even on the top and left.
    /// Reject other surfaces and propagate storage or curve validation errors.
    pub(crate) fn tensor_boundaries(&self) -> GeometryResult<[Curve3; 4]> {
        let (points, weights, spline) = match &self.data.geometry {
            SurfaceGeometry::RationalBezier(s) => (&s.control_points, &s.weights, None),
            SurfaceGeometry::Nurbs(s) => (&s.control_points, &s.weights, Some(s)),
            _ => return Err(GeometryError::UnsupportedSubdivision),
        };
        let edge = |axis, fixed| boundary(points, weights, axis, fixed, spline);
        Ok([
            edge(TensorAxis::U, 0)?,
            edge(TensorAxis::V, points[0].len() - 1)?,
            edge(TensorAxis::U, points.len() - 1)?,
            edge(TensorAxis::V, 0)?,
        ])
    }
}

/// Restrict a validated tensor to an extreme row or column. The caller
/// supplies the index on the fixed axis and the corresponding spline,
/// if any. Copy just the boundary coefficients and varying knots.
fn boundary(
    points: &[Vec<Point3>],
    weights: &[Vec<Real>],
    axis: TensorAxis,
    fixed: usize,
    spline: Option<&NurbsSurface>,
) -> GeometryResult<Curve3> {
    let (points, weights) = match axis {
        TensorAxis::U => (copy_slice(&points[fixed])?, copy_slice(&weights[fixed])?),
        TensorAxis::V => {
            let mut controls = reserved_geometry_buffer(points.len())?;
            let mut factors = reserved_geometry_buffer(weights.len())?;
            controls.extend(points.iter().map(|row| row[fixed].clone()));
            factors.extend(weights.iter().map(|row| row[fixed].clone()));
            (controls, factors)
        }
    };
    match spline {
        Some(s) => {
            let (degree, knots) = match axis {
                TensorAxis::U => (s.u_degree, &s.u_knots),
                TensorAxis::V => (s.v_degree, &s.v_knots),
            };
            Curve3::nurbs(degree, points, weights, copy_slice(knots)?)
        }
        None => Curve3::rational_bezier(points, weights),
    }
}

/// The same corner positions can define a rational wall with a different
/// interpolation. Only equal weights on a two-by-two net certify the
/// bilinear formula. Preserve the u-fast order even off the plane.
#[cfg(test)]
#[test]
fn loft_bilinear_corner_evidence() {
    let p = |x: i32, y: i32| Point3::new(x.into(), y.into(), (x * y).into());
    let controls = vec![vec![p(0, 0), p(1, 0)], vec![p(0, 1), p(1, 1)]];
    let mut weights = vec![vec![Real::from(3); 2]; 2];
    let wall = Surface::rational_bezier(controls.clone(), weights.clone()).unwrap();
    assert_eq!(
        wall.bilinear_corners().unwrap().unwrap(),
        [&p(0, 0), &p(1, 0), &p(0, 1), &p(1, 1)]
    );
    weights[1][1] = Real::from(4);
    assert!(
        Surface::rational_bezier(controls, weights)
            .unwrap()
            .bilinear_corners()
            .unwrap()
            .is_none()
    );
    let wide = Surface::rational_bezier(
        vec![
            vec![p(0, 0), p(1, 0), p(2, 0)],
            vec![p(0, 1), p(1, 1), p(2, 1)],
        ],
        vec![vec![Real::one(); 3]; 2],
    )
    .unwrap();
    assert!(wide.bilinear_corners().unwrap().is_none());
}

/// A=u⁴+v and B=v⁵+u give 20u³v⁴−1. Deny a derivative row,
/// both ends of the first product and both ends of the difference.
/// A retry must preserve the negative orientation at the origin.
#[cfg(test)]
#[test]
fn tensor_jacobian_storage() {
    let a = BivariatePolynomial::new(vec![
        vec![0.into(), 1.into()],
        vec![],
        vec![],
        vec![],
        vec![1.into()],
    ]);
    let b = BivariatePolynomial::new(vec![
        vec![0.into(), 0.into(), 0.into(), 0.into(), 0.into(), 1.into()],
        vec![1.into()],
    ]);
    let layout = std::alloc::Layout::array::<Real>(5).unwrap();
    let run = || jacobian(&a, &b);
    for skip in [0, 1, 5, 6, 10] {
        assert_eq!(
            crate::test_allocation::refuse(Some(layout), skip, run),
            Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        );
    }
    let mut expected = vec![vec![Real::zero(); 5]; 5];
    expected[0][0] = (-1).into();
    expected[3][4] = 20.into();
    assert_eq!(run().unwrap().coefficients, expected);
    assert_eq!(
        jacobian(&b, &a).unwrap(),
        hypersolve::bivariate_arithmetic::bivariate_scale(run().unwrap(), &(-1).into())
    );
}
