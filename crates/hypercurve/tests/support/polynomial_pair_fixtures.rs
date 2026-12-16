//! Exact incidence witnesses for pairs of branches and generated segments.

use hypercurve::{CurveParameter2, CurvePoint2, PolynomialCurveSet2, Real};
use hypersolve::BivariatePolynomial;
use std::cmp::Ordering;

/// Use the same branch selection as the native line fixtures.
#[path = "polynomial_graph.rs"]
mod graph;

/// Interpret entry `rows[i][j]` as the coefficient of xⁱyʲ.
/// Missing trailing entries, including empty rows, represent zero.
pub(super) fn polynomial(rows: &[&[i64]]) -> BivariatePolynomial {
    BivariatePolynomial::new(
        rows.iter()
            .map(|row| row.iter().copied().map(Real::from).collect())
            .collect(),
    )
}

/// Keep every selected branch in [−1, 1] × [−2, 2] under the default limits.
pub(super) fn curves(equation: BivariatePolynomial) -> PolynomialCurveSet2 {
    graph::curves(equation, [(-2).into(), 2.into()])
}

/// Require exact vanishing at the retained point using a unit denominator.
/// Branch selection and finite parameter membership need separate checks.
pub(super) fn on(point: &CurvePoint2, equation: BivariatePolynomial) {
    assert_eq!(
        point
            .rational_form(equation, polynomial(&[&[1]]))
            .unwrap()
            .compare_to_real(&Real::zero())
            .unwrap(),
        Ordering::Equal
    );
}

/// Sort two comparable parameters for source restriction. Reversing
/// traversal does not change which source interval the cut retains.
pub(super) fn ordered(mut bounds: [CurveParameter2; 2]) -> [CurveParameter2; 2] {
    if bounds[0].compare(&bounds[1]).unwrap() == Ordering::Greater {
        bounds.swap(0, 1);
    }
    bounds
}

/// Check both directions at an independently selected interior pair.
/// Comparing parameters also catches rebasing a clipped interval to [0, 1].
pub(super) fn paired(
    overlap: &hypercurve::CurveIntersectionOverlap2,
    first: &CurveParameter2,
    second: &CurveParameter2,
) {
    let mapped = overlap.second_parameter(first).unwrap().unwrap();
    assert_eq!(mapped.compare(second).unwrap(), Ordering::Equal);
    let inverse = overlap.first_parameter(second).unwrap().unwrap();
    assert_eq!(inverse.compare(first).unwrap(), Ordering::Equal);
}
