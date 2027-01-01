//! Refuse source copies, blossom buffers and power rows independently.
//! Inspect each report inside the work scope, then retry the same net.

use super::{cancel_each, cancel_row, ints, refuse_matching_row, refuse_row};
use hyperreal::Real;
use hypersolve::{
    BezierPowerBasisSubstitutionConfig, BezierPowerBasisSubstitutionStatus as Net,
    BsplineKnotSpanSubstitutionStatus as Span, HomogeneousCurveControlPoint2 as H,
    PolynomialCurvePoint2 as P, RationalCurveControlPoint2 as R, substitute_bezier_power_basis,
    substitute_bspline_knot_span_power_basis, substitute_nurbs_knot_span_power_basis,
    substitute_rational_bezier_power_basis,
};

/// The clamped polynomial is (2s, 4s−4s²) on the normalized interval.
fn net() -> [P; 3] {
    [(0, 0), (1, 2), (2, 0)].map(|(x, y)| P::new(x.into(), y.into()))
}

/// Negating the middle weight gives a double denominator zero at s=1/2.
fn weighted() -> [R; 3] {
    [(0, 0, 1), (1, 2, -1), (2, 0, 1)].map(|(x, y, w)| R::new(x.into(), y.into(), w.into()))
}

/// Both coefficient rows must be present before a polynomial can escape.
#[test]
fn bezier() {
    let controls = net();
    let run = || substitute_bezier_power_basis(&controls, Default::default());
    let refused = refuse_row::<P, _>(3, run);
    assert_eq!(refused.status, Net::StorageUnavailable);
    assert!(refused.control_points.is_empty() && refused.power_basis.is_none());
    for skip in 0..2 {
        let result = refuse_matching_row::<Real, _>(3, skip, run);
        assert_eq!(result.status, Net::StorageUnavailable);
        assert_eq!(result.control_points, controls);
        assert!(result.power_basis.is_none());
    }
    let retry = cancel_each(run, |report| {
        assert_eq!(report.status, Net::BudgetExhausted);
        assert!(report.power_basis.is_none());
    });
    assert_eq!(retry.status, Net::Constructed);
    assert_eq!(retry.control_points, controls);
    let curve = retry.power_basis.unwrap();
    assert_eq!(curve.x_coefficients, ints(&[0, 2, 0]));
    assert_eq!(curve.y_coefficients, ints(&[0, 4, -4]));
}

/// Check all three weighted control rows and their three expansions.
#[test]
fn rational() {
    let controls = weighted();
    let run = || substitute_rational_bezier_power_basis(&controls, Default::default());
    let failed = refuse_row::<R, _>(3, run);
    assert_eq!(failed.status, Net::StorageUnavailable);
    assert!(failed.control_points.is_empty() && failed.homogeneous_power_basis.is_none());
    for skip in 0..6 {
        let result = refuse_matching_row::<Real, _>(3, skip, run);
        assert_eq!(result.status, Net::StorageUnavailable);
        assert_eq!(result.control_points, controls);
        assert!(result.homogeneous_power_basis.is_none());
    }
    let retry = cancel_each(run, |report| {
        assert_eq!(report.status, Net::BudgetExhausted);
        assert!(report.homogeneous_power_basis.is_none());
    });
    assert_eq!(retry.status, Net::Constructed);
    assert_eq!(retry.control_points, controls);
    let curve = retry.homogeneous_power_basis.unwrap();
    assert_eq!(curve.x_numerator, ints(&[0, -2, 4]));
    assert_eq!(curve.y_numerator, ints(&[0, -4, 4]));
    assert_eq!(curve.weight, ints(&[1, -4, 4]));
}

/// Refuse the control list, each blossom workspace, the endpoint tuple
/// and both final rows. Only previously completed controls may survive.
#[test]
fn bspline() {
    let controls = net();
    let knots = ints(&[-3, -3, -3, 2, 2, 2]);
    let run =
        || substitute_bspline_knot_span_power_basis(&controls, &knots, 2, 2, Default::default());
    let domain = Some((Real::from(-3), Real::from(2)));
    for (skip, count) in [0, 0, 1, 2].into_iter().enumerate() {
        let result = refuse_matching_row::<P, _>(3, skip, run);
        assert_eq!(result.status, Span::StorageUnavailable);
        assert_eq!(result.span_domain, domain);
        assert_eq!(result.bezier_control_points, controls[..count]);
        assert!(result.power_basis.is_none());
    }
    let failed = refuse_row::<Real, _>(2, run);
    assert_eq!(failed.status, Span::StorageUnavailable);
    assert!(failed.bezier_control_points.is_empty() && failed.power_basis.is_none());
    for skip in 0..2 {
        let result = refuse_matching_row::<Real, _>(3, skip, run);
        assert_eq!(result.status, Span::StorageUnavailable);
        assert_eq!(result.bezier_control_points, controls);
        assert!(result.power_basis.is_none());
    }
    let retry = cancel_each(run, |report| {
        assert_eq!(report.status, Span::BudgetExhausted);
        assert!(report.power_basis.is_none());
    });
    assert_eq!(retry.status, Span::Constructed);
    assert_eq!(retry.span_domain, domain);
    assert_eq!(retry.bezier_control_points, controls);
    let curve = retry.power_basis.unwrap();
    assert_eq!(curve.x_coefficients, ints(&[0, 2, 0]));
    assert_eq!(curve.y_coefficients, ints(&[0, 4, -4]));
}

/// Distinguish the preliminary polynomial pass from the homogeneous
/// blossoms. A denied weight expansion cannot leave an affine success.
#[test]
fn nurbs() {
    let controls = weighted();
    let knots = ints(&[-3, -3, -3, 2, 2, 2]);
    let run =
        || substitute_nurbs_knot_span_power_basis(&controls, &knots, 2, 2, Default::default());
    let expected =
        [(0, 0, 1), (-1, -2, -1), (2, 0, 1)].map(|(x, y, w)| H::new(x.into(), y.into(), w.into()));
    for skip in 0..5 {
        let result = refuse_matching_row::<P, _>(3, skip, run);
        assert_eq!(result.status, Span::StorageUnavailable);
        assert!(result.homogeneous_bezier_control_points.is_empty());
        assert!(result.homogeneous_power_basis.is_none());
    }
    for (skip, count) in [0, 0, 1, 2].into_iter().enumerate() {
        let result = refuse_matching_row::<H, _>(3, skip, run);
        assert_eq!(result.status, Span::StorageUnavailable);
        assert_eq!(result.homogeneous_bezier_control_points, expected[..count]);
        assert!(result.homogeneous_power_basis.is_none());
    }
    for skip in 0..2 {
        let result = refuse_matching_row::<Real, _>(2, skip, run);
        assert_eq!(result.status, Span::StorageUnavailable);
        assert!(result.homogeneous_bezier_control_points.is_empty());
        assert!(result.homogeneous_power_basis.is_none());
    }
    for skip in 0..8 {
        let result = refuse_matching_row::<Real, _>(3, skip, run);
        assert_eq!(result.status, Span::StorageUnavailable);
        assert_eq!(
            result.homogeneous_bezier_control_points,
            expected[..if skip < 2 { 0 } else { 3 }]
        );
        assert!(result.homogeneous_power_basis.is_none());
    }
    let retry = cancel_each(run, |report| {
        assert_eq!(report.status, Span::BudgetExhausted);
        assert!(report.homogeneous_power_basis.is_none());
    });
    assert_eq!(retry.status, Span::Constructed);
    assert_eq!(retry.span_domain, Some((Real::from(-3), Real::from(2))));
    assert_eq!(retry.homogeneous_bezier_control_points, expected);
    let curve = retry.homogeneous_power_basis.unwrap();
    assert_eq!(curve.x_numerator, ints(&[0, -2, 4]));
    assert_eq!(curve.y_numerator, ints(&[0, -4, 4]));
    assert_eq!(curve.weight, ints(&[1, -4, 4]));
}

/// The degree is still known if the over-limit net cannot be copied.
#[test]
fn oversized() {
    let c = net();
    let w = weighted();
    let config = BezierPowerBasisSubstitutionConfig { max_degree: 1 };
    let polynomial = || substitute_bezier_power_basis(&c, config);
    let rational = || substitute_rational_bezier_power_basis(&w, config);
    let a = refuse_row::<P, _>(3, polynomial);
    let b = refuse_row::<R, _>(3, rational);
    for (status, degree) in [(a.status, a.degree), (b.status, b.degree)] {
        assert_eq!(status, Net::StorageUnavailable);
        assert_eq!(degree, Some(2));
    }
    assert!(a.control_points.is_empty() && a.power_basis.is_none());
    assert!(b.control_points.is_empty() && b.homogeneous_power_basis.is_none());
    let a = cancel_each(polynomial, |report| {
        assert_eq!(report.status, Net::BudgetExhausted)
    });
    let b = cancel_each(rational, |report| {
        assert_eq!(report.status, Net::BudgetExhausted)
    });
    assert_eq!(a.status, Net::DegreeExceeded);
    assert_eq!(b.status, Net::DegreeExceeded);
    assert_eq!(a.control_points, c);
    assert_eq!(b.control_points, w);
}

/// Above degree 32 refuse each input column and require in-place differences.
/// The last basis function must still give the monomial on retry.
#[test]
fn high_degree() {
    let mut c = vec![net()[0].clone(); 34];
    c[33] = net()[1].clone();
    let run =
        || substitute_bezier_power_basis(&c, BezierPowerBasisSubstitutionConfig { max_degree: 33 });
    for skip in 0..2 {
        let result = refuse_matching_row::<Real, _>(34, skip, run);
        assert_eq!(result.status, Net::StorageUnavailable);
        assert_eq!(result.control_points, c);
        assert!(result.power_basis.is_none());
    }
    // Any third coefficient row would trigger a refusal.
    let row = std::alloc::Layout::array::<Real>(34).unwrap();
    super::ROW.set(Some((row, 2)));
    let retry = run();
    assert_eq!(super::ROW.take(), Some((row, 0)));
    let curve = retry.power_basis.unwrap();
    let mut expected = vec![Real::zero(); 34];
    expected[33] = Real::one();
    assert_eq!(curve.x_coefficients, expected);
    expected[33] = Real::from(2);
    assert_eq!(curve.y_coefficients, expected);
}

/// Interrupt the final basis table before computing its quartic rows.
/// The complete allocation sweep runs alongside the row refusal checks
/// in the same test to keep the shared scalar history stable.
#[test]
fn basis_cancellation() {
    let knots = ints(&[2, 2, 2, 2, 2, 3, 3, 3, 3, 3]);
    let run = || hypersolve::curve_substitution::bspline_span_basis_power_basis(&knots, 4, 4, -512);
    cancel_row::<Vec<Real>>(5, || assert_eq!(run(), Err(Span::BudgetExhausted)));
    let basis = run().unwrap();
    assert_eq!(basis[0], ints(&[81, -108, 54, -12, 1]));
    assert_eq!(basis[4], ints(&[16, -32, 24, -8, 1]));
}

/// A prior denial takes precedence even over invalid inputs. Conversions
/// without that denial need no promotion or refinement units.
#[test]
fn first_denial() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, exhaustion, with_budget};
    let stopped = with_budget(WorkBudget::ZERO, || {
        let receipt = consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
        assert_eq!(
            substitute_bezier_power_basis(&[], Default::default()).status,
            Net::BudgetExhausted
        );
        assert_eq!(
            substitute_rational_bezier_power_basis(&[], Default::default()).status,
            Net::BudgetExhausted
        );
        assert_eq!(
            substitute_bspline_knot_span_power_basis(&[], &[], 0, 0, Default::default()).status,
            Span::BudgetExhausted
        );
        assert_eq!(
            substitute_nurbs_knot_span_power_basis(&[], &[], 0, 0, Default::default()).status,
            Span::BudgetExhausted
        );
        assert_eq!(exhaustion(), Some(receipt));
    });
    assert_eq!(
        stopped.result.unwrap_err().kind(),
        WorkKind::AlgebraicPromotion
    );
    with_budget(WorkBudget::ZERO, || {
        let report = substitute_nurbs_knot_span_power_basis(
            &weighted(),
            &ints(&[-3, -3, -3, 2, 2, 2]),
            2,
            2,
            Default::default(),
        );
        assert_eq!(
            report.homogeneous_power_basis.unwrap().weight,
            ints(&[1, -4, 4])
        );
    })
    .result
    .unwrap();
}
