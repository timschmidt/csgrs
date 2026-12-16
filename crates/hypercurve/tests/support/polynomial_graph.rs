//! Select real branches on a bounded rectangle for exact incidence tests.

use hypercurve::{PolynomialCurveSet2, Real};
use hypersolve::bivariate_topology::{
    BivariateCurveDomain, BivariateTopologyConfig, decompose_bivariate_curve,
};
use hypersolve::{AlgebraicFiberRootIsolationConfig, BivariatePolynomial};

/// Decompose the equation on [−1, 1] and the given closed ordinate interval.
/// Require success under the default topology and fiber isolation limits.
/// Preserve the solver's branch order and selected source for later queries.
pub(crate) fn curves(equation: BivariatePolynomial, y: [Real; 2]) -> PolynomialCurveSet2 {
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
