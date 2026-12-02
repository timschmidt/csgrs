//! Polynomial-fiber fixture shared by selected-field and open-path translation tests.

use hypercurve::{BezierParameter2, CurvePoint2, CurvePointDefinition2, Real};
use hypersolve::{BivariatePolynomial, IsolatedRootInterval};

/// Selects the positive root of y³ = n over x = n in the isolator [1, 2].
pub(super) fn cube_point(n: i32) -> CurvePoint2 {
    CurvePointDefinition2::PolynomialFiber {
        equation: BivariatePolynomial::new(vec![
            vec![0.into(), 0.into(), 0.into(), 1.into()],
            vec![(-1).into()],
        ]),
        parameter: BezierParameter2::Exact(Real::from(n)).into(),
        root: IsolatedRootInterval {
            lower: 1.into(),
            upper: 2.into(),
            exact_root: None,
            distinct_root_count: 1,
        },
    }
    .into_point()
    .unwrap()
}
