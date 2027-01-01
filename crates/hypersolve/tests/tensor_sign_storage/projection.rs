//! Check the direct projection and lift reports before scope exit.
//! A retry must recover the signed polynomial, maps or both residuals.
use super::*;
use hypersolve::RationalParametricCurve2;
use hypersolve::curve_resultant::{
    BivariatePolynomial as B, BivariatePolynomialComponentStatus as Component,
    CurveIntersectionParameterLiftStatus as Lift, CurveIntersectionResultantConfig as Config,
    CurveIntersectionResultantStatus as Projection,
    CurveResultantParameter::{First, Second},
    PolynomialParametricCurve2, linear_parameter_lifts_bivariate_polynomial_system as lift,
    parameter_component_bivariate_polynomial_system as component,
    resultant_bivariate_polynomial_system as project,
    resultant_parametric_curve_intersection as polynomial,
    resultant_rational_parametric_curve_intersection as rational,
};

/// Project (t,t) against (u,1) with both ordinary and homogeneous
/// coordinates. Distinct padding lengths target each equation before
/// projection. Both oriented determinants are the retained variable minus one.
#[test]
fn coordinate_grids() {
    let a = PolynomialParametricCurve2::new(ints(&[0, 1, 0, 0, 0]), ints(&[0, 1, 0, 0]));
    let b =
        PolynomialParametricCurve2::new(ints(&[0, 1, 0, 0, 0, 0, 0]), ints(&[1, 0, 0, 0, 0, 0]));
    let c = RationalParametricCurve2::new(
        a.x_coefficients.clone(),
        a.y_coefficients.clone(),
        ints(&[1, 0]),
    );
    let d = RationalParametricCurve2::new(
        b.x_coefficients.clone(),
        b.y_coefficients.clone(),
        ints(&[1]),
    );
    for axis in [First, Second] {
        let plain = || polynomial(&a, &b, axis, Config::default());
        let weighted = || rational(&c, &d, axis, Config::default());
        for denied in [
            refuse_row::<Real, _>(7, plain),
            refuse_row::<Real, _>(6, plain),
            refuse_row::<Vec<Real>, _>(5, weighted),
            refuse_row::<Vec<Real>, _>(4, weighted),
        ] {
            assert_eq!(denied.status, Projection::StorageUnavailable);
            assert_eq!(denied.retained_parameter, axis);
            assert_eq!(denied.degree_bound, 0);
            assert!(denied.resultant_coefficients.is_empty() && denied.resultant_error.is_none());
        }
        cancel_row::<Real>(7, || {
            let stopped = plain();
            assert_eq!(stopped.status, Projection::BudgetExhausted);
            assert!(stopped.resultant_coefficients.is_empty());
        });
        cancel_row::<Vec<Real>>(4, || {
            let stopped = weighted();
            assert_eq!(stopped.status, Projection::BudgetExhausted);
            assert!(stopped.resultant_coefficients.is_empty());
        });
        for retry in [plain(), weighted()] {
            assert_eq!(retry.status, Projection::Constructed);
            assert_eq!(retry.retained_parameter, axis);
            assert_eq!(retry.degree_bound, 1);
            assert_eq!(retry.resultant_coefficients, ints(&[-1, 1]));
        }
    }
}

/// A zero equation forces the resultant to zero. Component extraction
/// must retain that equation's authored shape and the other quotient.
#[test]
fn zero_equation_and_residual() {
    let zero = B::new(vec![vec![Real::zero(); 11], vec![]]);
    let line = B::new(vec![ints(&[0, 1]), ints(&[-1])]);
    let run = || project(&zero, &line, Second, Config::default());
    let denied = refuse_row::<Real, _>(1, run);
    assert_eq!(denied.status, Projection::StorageUnavailable);
    assert!(denied.resultant_coefficients.is_empty());
    cancel_row::<Real>(1, || {
        let stopped = run();
        assert_eq!(stopped.status, Projection::BudgetExhausted);
        assert!(stopped.resultant_coefficients.is_empty());
    });
    assert_eq!(run().resultant_coefficients, ints(&[0]));
    for (a, b, index) in [(&zero, &line, 0), (&line, &zero, 1)] {
        let run = || component(a, b, First, Config::default());
        let denied = refuse_row::<Real, _>(11, run);
        assert_eq!(denied.status, Component::StorageUnavailable);
        assert!(denied.reduced_equations.is_none() && denied.implicit_component.is_none());
        assert!(
            denied.numerator_coefficients.is_empty() && denied.denominator_coefficients.is_empty()
        );
        cancel_row::<Real>(11, || {
            let stopped = run();
            assert_eq!(stopped.status, Component::BudgetExhausted);
            assert!(stopped.reduced_equations.is_none() && stopped.implicit_component.is_none());
            assert!(
                stopped.numerator_coefficients.is_empty()
                    && stopped.denominator_coefficients.is_empty()
            );
        });
        let retry = run();
        assert_eq!(retry.status, Component::Rational);
        assert_eq!(retry.numerator_coefficients, ints(&[0, 1]));
        // Transposing the two rows stores the missing tu term explicitly.
        assert_eq!(retry.denominator_coefficients, ints(&[1, 0]));
        let residuals = retry.reduced_equations.unwrap();
        assert_eq!(residuals[index], zero);
        assert_eq!(residuals[1 - index], B::new(vec![ints(&[1])]));
    }
}

/// For u−t and u−1 the adjugate columns give (−1,−1) and (t,1).
/// Both recover u=1 at t=1. Transpose the axes and pad either or both
/// inputs without changing a sign, a power or the cofactor indices.
#[test]
fn padded_lift_maps() {
    for axis in [First, Second] {
        for mask in 0..4 {
            let (mut f, mut g) = match axis {
                First => (vec![ints(&[0, 1]), ints(&[-1])], vec![ints(&[-1, 1])]),
                Second => (
                    vec![ints(&[0, -1]), ints(&[1])],
                    vec![ints(&[-1]), ints(&[1])],
                ),
            };
            for (bit, rows) in [(1, &mut f), (2, &mut g)] {
                if mask & bit != 0 {
                    match axis {
                        First => rows[0].push(Real::zero()),
                        Second => rows.push(vec![]),
                    }
                }
            }
            let (f, g) = (B::new(f), B::new(g));
            let report = lift(&f, &g, axis, Config::default());
            assert_eq!(report.status, Lift::Constructed);
            assert_eq!(report.retained_parameter, axis);
            assert_eq!(report.degree_bound, 1);
            assert_eq!(report.maps.len(), 2);
            for (index, (n, d)) in [(ints(&[-1]), ints(&[-1])), (ints(&[0, 1]), ints(&[1]))]
                .into_iter()
                .enumerate()
            {
                let map = &report.maps[index];
                assert_eq!(map.cofactor_row, index);
                assert_eq!(map.numerator_coefficients, n);
                assert_eq!(map.denominator_coefficients, d);
            }
        }
    }
}

/// Stop during construction of the two-by-two Sylvester matrix or its
/// first minor. A nested work denial must not become a determinant failure.
#[test]
fn cancelled_lift() {
    let x = B::new(vec![ints(&[0, 1]), ints(&[-1])]);
    let y = B::new(vec![ints(&[-1, 1])]);
    let run = || lift(&x, &y, First, Config::default());
    cancel_row::<Real>(1, || {
        let stopped = run();
        assert_eq!(stopped.status, Lift::BudgetExhausted);
        assert!(stopped.maps.is_empty());
    });
    assert_eq!(run().maps.len(), 2);
}

/// The first two-slot scalar row is inside the cofactor of the
/// three-by-three matrix for u−t² and u²−1. The matrix uses degree
/// one for the first equation despite its four stored coefficients.
/// Preserve the determinant receipt so callers can distinguish a
/// cancellation from an undecided pivot.
#[test]
fn cancelled_minor_keeps_receipt() {
    let x = B::new(vec![ints(&[0, 1, 0, 0]), vec![], ints(&[-1])]);
    let y = B::new(vec![ints(&[-1, 0, 1])]);
    let run = || lift(&x, &y, First, Config::default());
    cancel_row::<Real>(2, || {
        let stopped = run();
        assert_eq!(stopped.status, Lift::BudgetExhausted);
        assert!(stopped.maps.is_empty());
        let Some(hypersolve::BareissError::WorkDenied(error)) = stopped.determinant_error else {
            panic!("expected nested cofactor denial")
        };
        assert_eq!(
            error.kind(),
            hypersolve::work_budget::WorkKind::Cancellation
        );
    });
    let retry = run();
    assert_eq!(retry.status, Lift::Constructed);
    let map = &retry.maps[0];
    assert_eq!(map.cofactor_row, 0);
    assert_eq!(map.numerator_coefficients, ints(&[0, 0, -1]));
    assert_eq!(map.denominator_coefficients, ints(&[-1]));
}

/// u²−t has no rational root over the retained polynomial ring.
/// The second equation stores 17 rows. Interrupt its residual copy
/// after the implicit factor and first quotient have been computed.
#[test]
fn cancelled_implicit_residual() {
    let source = B::new(vec![ints(&[0, 0, 1]), ints(&[-1])]);
    let mut padded = source.clone();
    padded.coefficients.resize_with(17, Vec::new);
    let run = || component(&source, &padded, First, Config::default());
    cancel_row::<Vec<Real>>(17, || {
        let stopped = run();
        assert_eq!(stopped.status, Component::BudgetExhausted);
        assert!(stopped.implicit_component.is_none() && stopped.reduced_equations.is_none());
        assert!(
            stopped.numerator_coefficients.is_empty()
                && stopped.denominator_coefficients.is_empty()
        );
    });
    let retry = run();
    assert_eq!(retry.status, Component::Implicit);
    assert_eq!(
        retry.implicit_component.unwrap().coefficients,
        [ints(&[0, 0, -1]), ints(&[1])]
    );
    for quotient in retry.reduced_equations.unwrap() {
        assert_eq!(quotient.coefficients, [ints(&[-1])]);
    }
}

/// On u⁶=x the map 0/0 excludes every source. Refuse the final
/// seven-coefficient export row or cancel during the transpose.
/// Neither failure may publish a partial factor or a candidate.
#[test]
fn undefined_rational_map_export() {
    use hypersolve::{
        AlgebraicFiberPolynomialImageProjectionConfig as Limits,
        AlgebraicFiberPolynomialImageProjectionStatus as Status,
        project_algebraic_fiber_rational_image_relation,
    };
    let root = sqrt2();
    let fiber = B::new(vec![ints(&[0, 0, 0, 0, 0, 0, 1]), ints(&[-1])]);
    let zero = B::new(vec![ints(&[0])]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || {
            project_algebraic_fiber_rational_image_relation(
                &fiber,
                First,
                &zero,
                &zero,
                &root,
                Limits {
                    max_fiber_degree: 6,
                    max_retained_degree: 2,
                    max_image_degree_bound: 0,
                },
                policy,
            )
        };
        let refused = refuse_final_row::<Real, _>(7, run);
        assert_eq!(refused.status, Status::StorageUnavailable);
        assert_eq!((refused.fiber_degree, refused.image_degree_bound), (6, 0));
        assert!(refused.coefficients.is_empty());
        assert!(refused.retained_relation.is_none());
        assert!(refused.identically_zero_fiber_factor.is_none());
        cancel_row::<Real>(7, || {
            let stopped = run();
            assert_eq!(stopped.status, Status::BudgetExhausted);
            assert_eq!((stopped.fiber_degree, stopped.image_degree_bound), (6, 0));
            assert!(stopped.coefficients.is_empty());
            assert!(stopped.retained_relation.is_none());
            assert!(stopped.identically_zero_fiber_factor.is_none());
        });
        let retry = run();
        assert_eq!(retry.status, Status::IdenticallyZeroImageRelation);
        assert_eq!(retry.certainty, hyperlimit::Certainty::Exact);
        assert!(retry.coefficients.is_empty());
        assert!(retry.retained_relation.is_none());
        assert_eq!(
            retry.identically_zero_fiber_factor.unwrap().coefficients,
            [ints(&[0, 0, 0, 0, 0, 0, 1]), ints(&[-1, 0, 0, 0, 0, 0, 0])]
        );
        #[cfg(feature = "dispatch-trace")]
        check_quotient_dispatch(run, 0, 15, 0);
    }
}
