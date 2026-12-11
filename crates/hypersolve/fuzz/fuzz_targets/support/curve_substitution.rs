//! Check degree-one Bézier and clamped spline conversions in Cartesian and
//! homogeneous coordinates. For the rational parabola, clearing 1 + t in the
//! height equation gives the expected resultant t² − ht − h.

use hyperreal::Real;
use hypersolve::{
    BezierPowerBasisSubstitutionConfig, BezierPowerBasisSubstitutionStatus,
    BsplineKnotSpanSubstitutionConfig, BsplineKnotSpanSubstitutionStatus,
    CurveIntersectionResultantConfig, CurveIntersectionResultantStatus, CurveResultantParameter,
    HomogeneousCurveControlPoint2, PolynomialCurvePoint2, PolynomialParametricCurve2,
    RationalBezierPowerBasisSubstitutionStatus, RationalCurveControlPoint2,
    RationalParametricCurve2, resultant_rational_parametric_curve_intersection,
    substitute_bezier_power_basis, substitute_bspline_knot_span_power_basis,
    substitute_nurbs_knot_span_power_basis, substitute_rational_bezier_power_basis,
};

/// Embed a signed input integer exactly in a solver coefficient or expected value.
fn real(value: i64) -> Real {
    Real::from(value)
}

/// Use integer Cartesian coordinates for one Bézier or spline control.
fn point(x: i64, y: i64) -> PolynomialCurvePoint2 {
    PolynomialCurvePoint2::new(real(x), real(y))
}

/// Pair the Cartesian control with its exact positive integer weight.
fn weighted(x: i64, y: i64, weight: i64) -> RationalCurveControlPoint2 {
    RationalCurveControlPoint2::new(real(x), real(y), real(weight))
}

/// Check degree-one Bézier and clamped spline conversions in Cartesian and
/// homogeneous coordinates. For the rational parabola, clearing 1 + t in the
/// height equation gives the expected resultant t² − ht − h.
pub(super) fn check(data: [i16; 4]) {
    let x0 = i64::from(data[0] % 32);
    let y0 = i64::from(data[1] % 32);
    let x1 = i64::from(data[2] % 32);
    let y1 = i64::from(data[3] % 32);
    let substitution = substitute_bezier_power_basis(
        &[point(x0, y0), point(x1, y1)],
        BezierPowerBasisSubstitutionConfig::default(),
    );
    assert_eq!(
        substitution.status,
        BezierPowerBasisSubstitutionStatus::Constructed
    );
    let curve = substitution.power_basis.unwrap();
    assert_eq!(curve.x_coefficients, vec![real(x0), real(x1 - x0)]);
    assert_eq!(curve.y_coefficients, vec![real(y0), real(y1 - y0)]);

    let w0 = i64::from((data[0] % 8).abs()) + 1;
    let w1 = i64::from((data[1] % 8).abs()) + 1;
    let rational_substitution = substitute_rational_bezier_power_basis(
        &[weighted(x0, y0, w0), weighted(x1, y1, w1)],
        BezierPowerBasisSubstitutionConfig::default(),
    );
    assert_eq!(
        rational_substitution.status,
        RationalBezierPowerBasisSubstitutionStatus::Constructed
    );
    let rational_curve = rational_substitution.homogeneous_power_basis.unwrap();
    assert_eq!(
        rational_curve.x_numerator,
        vec![real(x0 * w0), real(x1 * w1 - x0 * w0)]
    );
    assert_eq!(
        rational_curve.y_numerator,
        vec![real(y0 * w0), real(y1 * w1 - y0 * w0)]
    );
    assert_eq!(rational_curve.weight, vec![real(w0), real(w1 - w0)]);

    let bspline = substitute_bspline_knot_span_power_basis(
        &[point(x0, y0), point(x1, y1)],
        &[real(0), real(0), real(1), real(1)],
        1,
        1,
        BsplineKnotSpanSubstitutionConfig::default(),
    );
    assert_eq!(
        bspline.status,
        BsplineKnotSpanSubstitutionStatus::Constructed
    );
    assert_eq!(
        bspline.bezier_control_points,
        vec![point(x0, y0), point(x1, y1)]
    );

    let nurbs = substitute_nurbs_knot_span_power_basis(
        &[weighted(x0, y0, w0), weighted(x1, y1, w1)],
        &[real(0), real(0), real(1), real(1)],
        1,
        1,
        BsplineKnotSpanSubstitutionConfig::default(),
    );
    assert_eq!(nurbs.status, BsplineKnotSpanSubstitutionStatus::Constructed);
    assert_eq!(
        nurbs.homogeneous_bezier_control_points,
        vec![
            HomogeneousCurveControlPoint2::new(real(x0 * w0), real(y0 * w0), real(w0)),
            HomogeneousCurveControlPoint2::new(real(x1 * w1), real(y1 * w1), real(w1)),
        ]
    );

    let height = i64::from((data[0] % 16).abs()) + 1;
    let weighted_parabola = RationalParametricCurve2::new(
        vec![real(0), real(1)],
        vec![real(0), real(0), real(1)],
        vec![real(1), real(1)],
    );
    let horizontal = RationalParametricCurve2::from_polynomial(&PolynomialParametricCurve2::new(
        vec![real(0), real(1)],
        vec![real(height)],
    ));
    let report = resultant_rational_parametric_curve_intersection(
        &weighted_parabola,
        &horizontal,
        CurveResultantParameter::First,
        CurveIntersectionResultantConfig::default(),
    );
    assert_eq!(report.status, CurveIntersectionResultantStatus::Constructed);
    assert_eq!(
        report.resultant_coefficients,
        vec![real(-height), real(-height), real(1)]
    );
}
