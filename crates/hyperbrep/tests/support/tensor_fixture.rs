//! Independent Bernstein nets and exact polynomial fixtures for tensor sections and their derivatives.

use hyperbrep::*;
use hypersolve::BivariatePolynomial;

/// Construct an exact rational fixture scalar from integers with a nonzero denominator.
pub(super) fn q(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}
/// Construct a bivariate power polynomial with outer index in u and inner index in v.
pub(super) fn polynomial(rows: Vec<Vec<Real>>) -> BivariatePolynomial {
    BivariatePolynomial::new(rows)
}
/// Return the unit weight polynomial for an unweighted graph patch.
pub(super) fn one() -> BivariatePolynomial {
    polynomial(vec![vec![1.into()]])
}
/// Return the first parameter u as a homogeneous coordinate numerator.
pub(super) fn x() -> BivariatePolynomial {
    polynomial(vec![vec![0.into()], vec![1.into()]])
}
/// Return the second parameter v as a homogeneous coordinate numerator.
pub(super) fn y() -> BivariatePolynomial {
    polynomial(vec![vec![0.into(), 1.into()]])
}
/// Return the squared distance from (1/2, 1/2) minus 1/16 on the unit parameter square.
pub(super) fn circle() -> BivariatePolynomial {
    polynomial(vec![
        vec![q(7, 16), (-1).into(), 1.into()],
        vec![(-1).into()],
        vec![1.into()],
    ])
}
/// Compute a binomial coefficient for the small fixture degrees, with 0 ≤ k ≤ n ≤ 8.
pub(super) fn binomial(n: usize, k: usize) -> i32 {
    (0..k).fold(1, |value, i| value * (n - i) as i32 / (i + 1) as i32)
}
/// Expand homogeneous power polynomials into Bernstein controls and weights on the unit square.
/// The fixture supports degrees up to eight and requires nonzero Bernstein weights.
pub(super) fn tensor_net(
    coordinates: [BivariatePolynomial; 3],
    weight: BivariatePolynomial,
) -> (Vec<Vec<Point3>>, Vec<Vec<Real>>) {
    let polynomials = [
        coordinates[0].clone(),
        coordinates[1].clone(),
        coordinates[2].clone(),
        weight,
    ];
    let n = polynomials
        .iter()
        .map(|p| p.coefficients.len().saturating_sub(1))
        .max()
        .unwrap()
        .max(2);
    let m = polynomials
        .iter()
        .flat_map(|p| &p.coefficients)
        .map(|row| row.len().saturating_sub(1))
        .max()
        .unwrap()
        .max(2);
    assert!(n <= 8 && m <= 8);
    let bernstein = |p: &BivariatePolynomial, i, j| {
        let mut value = Real::zero();
        for (k, row) in p.coefficients.iter().enumerate().take(i + 1) {
            for (l, coefficient) in row.iter().enumerate().take(j + 1) {
                value += coefficient
                    * q(binomial(i, k), binomial(n, k))
                    * q(binomial(j, l), binomial(m, l));
            }
        }
        value
    };
    let mut points = Vec::new();
    let mut weights = Vec::new();
    for j in 0..=m {
        let mut row = Vec::new();
        let mut wrow = Vec::new();
        for i in 0..=n {
            let w = bernstein(&polynomials[3], i, j);
            let coords = (0..3)
                .map(|axis| (bernstein(&polynomials[axis], i, j) / &w).unwrap())
                .collect::<Vec<_>>();
            row.push(Point3::new(
                coords[0].clone(),
                coords[1].clone(),
                coords[2].clone(),
            ));
            wrow.push(w);
        }
        points.push(row);
        weights.push(wrow);
    }
    (points, weights)
}
/// Construct a positive-weight Bézier patch from the same homogeneous power polynomials.
pub(super) fn tensor(
    coordinates: [BivariatePolynomial; 3],
    weight: BivariatePolynomial,
) -> Surface {
    let (points, weights) = tensor_net(coordinates, weight);
    Surface::rational_bezier(points, weights).unwrap()
}
/// Construct the oriented xy-plane with the identity parameter frame.
pub(super) fn plane() -> Surface {
    Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap()
}
/// Extract every curve branch of a curve-only section and fail on another intersection outcome.
pub(super) fn branches(result: SurfaceSurfaceIntersection) -> Vec<SurfaceIntersectionCurve> {
    match result {
        SurfaceSurfaceIntersection::Curve(c) => vec![*c],
        SurfaceSurfaceIntersection::Curves(c) => c,
        other => panic!("expected complete curve branches, got {other:?}"),
    }
}
