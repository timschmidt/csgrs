//! Exact graph and segment constructors for polynomial line section tests.

use hypercurve::{Curve2, LineSeg2, Point2, PolynomialCurveSet2, Real};
use hypersolve::bivariate_topology::{
    BivariateCurveDomain, BivariateTopologyConfig, decompose_bivariate_curve,
};
use hypersolve::{AlgebraicFiberRootIsolationConfig, BivariatePolynomial};

/// Decompose the equation on [−1, 1] and the given closed ordinate interval.
/// Require success under the default topology and fiber isolation limits.
/// Preserve the solver's branch order and selected source for later queries.
pub(super) fn curves(equation: BivariatePolynomial, y: [Real; 2]) -> PolynomialCurveSet2 {
    let topology = decompose_bivariate_curve(
        &equation,
        &BivariateCurveDomain {
            first: [(-1).into(), 1.into()],
            second: y,
        },
        BivariateTopologyConfig::default(),
    )
    .unwrap();
    PolynomialCurveSet2::from_topology(topology, AlgebraicFiberRootIsolationConfig::default())
        .unwrap()
}

/// Construct a directed native segment between distinct Cartesian endpoints.
/// Its source parameter runs from zero to one.
pub(super) fn line(x0: Real, y0: Real, x1: Real, y1: Real) -> Curve2 {
    LineSeg2::try_new(Point2::new(x0, y0), Point2::new(x1, y1))
        .unwrap()
        .into()
}
