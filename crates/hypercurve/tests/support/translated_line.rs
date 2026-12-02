//! Endpoint checks shared by native replay fixtures carrying a point on a directed line.

use hypercurve::{Curve2, CurveFamily2, CurvePoint2, Real};
use hypersolve::BivariatePolynomial;
use std::cmp::Ordering;

/// Verify the two endpoints encode the directed unit translation carried by the saved line.
pub(super) fn translated_line_start(line: &Curve2) -> CurvePoint2 {
    let x = BivariatePolynomial::new(vec![vec![], vec![Real::one()]]);
    let y = BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()]]);
    let one = BivariatePolynomial::new(vec![vec![Real::one()]]);
    assert_eq!(line.family(), CurveFamily2::Line);
    let start = line.start();
    let end = line.end();
    assert_eq!(
        end.rational_form(x.clone(), one.clone())
            .unwrap()
            .subtract(&start.rational_form(x, one.clone()).unwrap())
            .unwrap()
            .compare_to_real(&Real::one())
            .unwrap(),
        Ordering::Equal
    );
    assert_eq!(
        end.rational_form(y.clone(), one.clone())
            .unwrap()
            .compare(&start.rational_form(y, one).unwrap())
            .unwrap(),
        Ordering::Equal
    );
    start
}
