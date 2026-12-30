//! Regressions for exact degree evidence and the domain of homogeneous projection.

use super::*;
use crate::test_support::terminal_zero;

/// The ragged input x^65536 + y^65537 has only two nonzero terms. Its
/// resultant and cofactor degree bounds exceed 32 bits before elimination.
#[test]
fn sparse_bidegrees_are_admitted_before_spending_a_promotion() {
    use crate::work_budget::{WorkBudget, with_budget};

    let mut rows = vec![Vec::new(); 65_537];
    rows[0] = vec![Real::zero(); 65_538];
    rows[0][65_537] = Real::one();
    rows[65_536] = vec![Real::one()];
    let equation = BivariatePolynomial::new(rows);
    let axis = CurveResultantParameter::First;
    for cap in [0, usize::MAX] {
        // On the wider host every bound fits. Only exercise the refused
        // constructions here, without allocating any interpolation grid.
        if cap == usize::MAX && usize::BITS > 32 {
            continue;
        }
        let config = CurveIntersectionResultantConfig {
            max_resultant_degree: cap,
            ..Default::default()
        };
        let run = with_budget(WorkBudget::ZERO, || {
            let projection =
                resultant_bivariate_polynomial_system(&equation, &equation, axis, config);
            assert_eq!(
                projection.status,
                CurveIntersectionResultantStatus::DegreeBoundExceeded
            );
            assert!(projection.resultant_coefficients.is_empty());
            let lift = linear_parameter_lifts_bivariate_polynomial_system(
                &equation, &equation, axis, config,
            );
            assert_eq!(
                lift.status,
                CurveIntersectionParameterLiftStatus::DegreeBoundExceeded
            );
            assert!(lift.maps.is_empty());
            let component =
                parameter_component_bivariate_polynomial_system(&equation, &equation, axis, config);
            assert_eq!(
                component.status,
                BivariatePolynomialComponentStatus::DegreeBoundExceeded
            );
            assert!(component.reduced_equations.is_none());
            for (actual, bound) in [
                (projection.degree_bound, 2 * 65_537 * 65_536_u64),
                (lift.degree_bound, (2 * 65_537 - 1) * 65_536_u64),
                (component.degree_bound, 2 * 65_536 * 65_536_u64),
            ] {
                assert_eq!(actual, usize::try_from(bound).unwrap_or(usize::MAX));
            }
        });
        run.result.unwrap();
        assert_eq!(run.usage.promotions, 0);
    }
}

/// A single certified nonzero term disproves polynomial zero in either coefficient order.
#[test]
fn mixed_weight_coefficients() {
    let unknown = terminal_zero();
    for weight in [
        vec![unknown.clone(), real(1)],
        vec![real(-1), unknown.clone()],
    ] {
        assert_eq!(is_zero_polynomial(&weight, -64), Ok(false));
    }
    assert_eq!(is_zero_polynomial(&[real(0), unknown], -64), Err(1));
}

/// For (t−1,0,t+h) against (0,uᵐ,1), the projection is (t−1)ᵐ even at the
/// unresolved sample t=0. Exchange coordinates and operands to test both matrix blocks.
#[test]
fn mixed_weight_projects_a_defined_intersection() {
    for (ordinate, expected) in [
        (vec![real(0), real(1)], vec![real(-1), real(1)]),
        (
            vec![real(0), real(0), real(1)],
            vec![real(1), real(-2), real(1)],
        ),
    ] {
        let mut first = RationalParametricCurve2::new(
            vec![real(-1), real(1)],
            vec![real(0)],
            vec![terminal_zero(), real(1)],
        );
        let mut second = RationalParametricCurve2::new(vec![real(0)], ordinate, vec![real(1)]);
        for _ in 0..2 {
            for (left, right, retained) in [
                (&first, &second, CurveResultantParameter::First),
                (&second, &first, CurveResultantParameter::Second),
            ] {
                let report = resultant_rational_parametric_curve_intersection(
                    left,
                    right,
                    retained,
                    CurveIntersectionResultantConfig::default(),
                );
                assert_eq!(report.status, CurveIntersectionResultantStatus::Constructed);
                assert_eq!(report.resultant_coefficients, expected);
            }
            std::mem::swap(&mut first.x_numerator, &mut first.y_numerator);
            std::mem::swap(&mut second.x_numerator, &mut second.y_numerator);
        }
    }
}

/// Either identically zero denominator invalidates the pair even when the other is undecidable.
#[test]
fn invalid_weight_in_either_operand() {
    let curve = |weight| RationalParametricCurve2::new(vec![real(0)], vec![real(1)], vec![weight]);
    let invalid = curve(real(0));
    let unresolved = curve(terminal_zero());
    let valid = curve(real(1));
    for (first, second, status) in [
        (
            &unresolved,
            &invalid,
            CurveIntersectionResultantStatus::InvalidHomogeneousWeight,
        ),
        (
            &invalid,
            &unresolved,
            CurveIntersectionResultantStatus::InvalidHomogeneousWeight,
        ),
        (
            &valid,
            &unresolved,
            CurveIntersectionResultantStatus::UndecidedCoefficient,
        ),
        (
            &unresolved,
            &valid,
            CurveIntersectionResultantStatus::UndecidedCoefficient,
        ),
    ] {
        for retained in [
            CurveResultantParameter::First,
            CurveResultantParameter::Second,
        ] {
            let report = resultant_rational_parametric_curve_intersection(
                first,
                second,
                retained,
                CurveIntersectionResultantConfig::default(),
            );
            assert_eq!(report.status, status);
            assert_eq!(report.retained_parameter, retained);
            assert_eq!(report.eliminated_parameter, opposite_parameter(retained));
            assert_eq!(report.degree_bound, 0);
            assert!(report.resultant_coefficients.is_empty());
            assert_eq!(report.resultant_error, None);
        }
    }
}

/// Separate pure powers witness every axis maximum even when the mixed term is unresolved.
#[test]
fn tensor_degree_with_unresolved_mixed_term() {
    let mut grid = vec![vec![vec![real(0); 3]; 3]; 3];
    grid[1][1][1] = terminal_zero();
    grid[2][0][0] = real(1);
    grid[0][2][0] = real(-1);
    grid[0][0][2] = real(1);
    let mut triple = TrivariatePolynomial::new(grid.clone());
    assert_eq!(certified_trivariate_degree(&triple, -64), Ok(Some([2; 3])));
    let mut tensor = vec![grid, vec![], vec![vec![vec![real(1)]]]];
    assert_eq!(
        certified_quadrivariate_degree(&QuadrivariatePolynomial::new(tensor.clone()), -64),
        Ok(Some([2; 4]))
    );
    // Elimination against z=0 drops the unknown mixed term. Every retained
    // pure square must still appear with its original sign and magnitude.
    let constraint = [real(0), real(1)];
    for axis in [
        TrivariatePolynomialAxis::First,
        TrivariatePolynomialAxis::Second,
        TrivariatePolynomialAxis::Third,
    ] {
        let report = resultant_trivariate_polynomial_univariate_constraint(
            &triple,
            &constraint,
            axis,
            CurveIntersectionResultantConfig::default(),
        );
        assert_eq!(
            report.status,
            TrivariateConstraintResultantStatus::Constructed
        );
        assert_eq!(report.degree_bounds, [2, 2]);
        let signs = match axis {
            TrivariatePolynomialAxis::First => [-1, 1],
            TrivariatePolynomialAxis::Second => [1, 1],
            TrivariatePolynomialAxis::Third => [1, -1],
        };
        assert_eq!(
            report.resultant.unwrap(),
            BivariatePolynomial::new(vec![
                vec![real(0), real(0), real(signs[1])],
                vec![],
                vec![real(signs[0])]
            ])
        );
    }
    let report = resultant_quadrivariate_polynomial_fourth_axis_constraint(
        &QuadrivariatePolynomial::new(tensor.clone()),
        &constraint,
        CurveIntersectionResultantConfig::default(),
    );
    assert_eq!(
        report.status,
        TrivariateConstraintResultantStatus::Constructed
    );
    assert_eq!(report.degree_bounds, [2; 3]);
    assert_eq!(
        report.resultant.unwrap(),
        TrivariatePolynomial::new(vec![
            vec![vec![real(0), real(0), real(-1)], vec![], vec![real(1)]],
            vec![],
            vec![vec![real(1)]]
        ])
    );
    tensor.push(vec![vec![vec![terminal_zero()]]]);
    assert_eq!(
        certified_quadrivariate_degree(&QuadrivariatePolynomial::new(tensor), -64),
        Err(())
    );

    triple.coefficients[1][1].resize(4, real(0));
    triple.coefficients[1][1][3] = terminal_zero();
    assert_eq!(certified_trivariate_degree(&triple, -64), Err(()));
}

/// The source chart (t(t−1),0,t−1) excludes t=1 even though both cross equations vanish there.
#[test]
fn projective_base_point_survives_elimination() {
    let horizontal = RationalParametricCurve2::new(
        vec![real(0), real(-1), real(1)],
        vec![real(0)],
        vec![real(-1), real(1)],
    );
    let vertical =
        RationalParametricCurve2::new(vec![real(2)], vec![real(0), real(1)], vec![real(1)]);
    let project = |axis| {
        resultant_rational_parametric_curve_intersection(
            &horizontal,
            &vertical,
            axis,
            CurveIntersectionResultantConfig::default(),
        )
    };
    let t = project(CurveResultantParameter::First);
    assert_eq!(t.status, CurveIntersectionResultantStatus::Constructed);
    assert_eq!(t.resultant_coefficients, vec![real(2), real(-3), real(1)]);
    assert_eq!(Real::eval_poly(&horizontal.weight, &real(1)), real(0));
    assert_eq!(Real::eval_poly(&horizontal.weight, &real(2)), real(1));
    assert_eq!(Real::eval_poly(&horizontal.x_numerator, &real(2)), real(2));
    let u = project(CurveResultantParameter::Second);
    assert_eq!(u.status, CurveIntersectionResultantStatus::Constructed);
    assert_eq!(u.resultant_coefficients, vec![real(0)]);
}

/// Each interpolation axis needs degree+1 nodes, and their product must fit in usize.
#[test]
fn interpolation_grid_cardinality_overflow() {
    assert!(interpolation_grid_exceeds_budget(
        [usize::MAX, 0],
        usize::MAX
    ));
    assert!(interpolation_grid_exceeds_budget(
        [usize::MAX - 1, 1],
        usize::MAX
    ));
    for axis in 0..3 {
        let mut degrees = [0; 3];
        degrees[axis] = usize::MAX;
        assert!(interpolation_grid_exceeds_budget(degrees, usize::MAX));
        degrees[axis] -= 1;
        assert!(!interpolation_grid_exceeds_budget(degrees, usize::MAX));
        degrees[(axis + 1) % 3] = 1;
        assert!(interpolation_grid_exceeds_budget(degrees, usize::MAX));
    }
}

/// A zero tensor has zero resultant only after admission of its root constraint.
#[test]
fn zero_tensor_requires_a_nonconstant_constraint() {
    let config = CurveIntersectionResultantConfig::default();
    let triple = TrivariatePolynomial::new(vec![vec![vec![real(0)]]]);
    let quad = QuadrivariatePolynomial::new(vec![vec![vec![vec![real(0)]]]]);
    for (constraint, expected) in [
        (vec![], TrivariateConstraintResultantStatus::EmptyPolynomial),
        (
            vec![real(0)],
            TrivariateConstraintResultantStatus::InvalidConstraint,
        ),
        (
            vec![real(3), real(0)],
            TrivariateConstraintResultantStatus::InvalidConstraint,
        ),
        (
            vec![real(1), terminal_zero()],
            TrivariateConstraintResultantStatus::UndecidedCoefficient,
        ),
        (
            vec![real(1), real(2)],
            TrivariateConstraintResultantStatus::Constructed,
        ),
    ] {
        let four =
            resultant_quadrivariate_polynomial_fourth_axis_constraint(&quad, &constraint, config);
        assert_eq!(four.status, expected);
        assert_eq!(
            four.resultant,
            (expected == TrivariateConstraintResultantStatus::Constructed).then(|| triple.clone())
        );
        for axis in [
            TrivariatePolynomialAxis::First,
            TrivariatePolynomialAxis::Second,
            TrivariatePolynomialAxis::Third,
        ] {
            let three = resultant_trivariate_polynomial_univariate_constraint(
                &triple,
                &constraint,
                axis,
                config,
            );
            assert_eq!(three.status, expected);
            assert_eq!(
                three.resultant,
                (expected == TrivariateConstraintResultantStatus::Constructed)
                    .then(|| BivariatePolynomial::new(vec![vec![real(0)]]))
            );
        }
    }
}

/// With z² + tz + 1 + δt and the constraint z², the input degrees
/// are witnessed by z² and tz. The constant term of the first minor
/// is −1−δt. Its t degree requires a decision about δ. The same
/// unresolved coefficient occurs in the norm modulo z.
#[test]
fn unresolved_interpolant_is_not_a_failed_division() {
    let p = TrivariatePolynomial::new(vec![
        vec![vec![real(1), real(0), real(1)]],
        vec![vec![terminal_zero(), real(1)]],
    ]);
    let w = QuadrivariatePolynomial::new(
        p.coefficients
            .iter()
            .cloned()
            .map(|row| vec![row])
            .collect(),
    );
    let c = [real(0), real(0), real(1)];
    let q = TrivariatePolynomial::new(vec![vec![c.to_vec()]]);
    let z = TrivariatePolynomialAxis::Third;
    let cfg = CurveIntersectionResultantConfig::default();
    let r3 = resultant_trivariate_polynomial_univariate_constraint(&p, &c[1..], z, cfg);
    let r4 = resultant_quadrivariate_polynomial_fourth_axis_constraint(&w, &c[1..], cfg);
    let m3 = subresultant_trivariate_polynomial_univariate_constraint(&p, &c, z, 1, cfg);
    let m4 = subresultant_quadrivariate_polynomial_fourth_axis_constraint(&w, &c, 1, cfg);
    let pair = subresultant_trivariate_polynomial_system(&p, &q, z, 1, cfg);
    for status in [r3.status, r4.status] {
        assert_eq!(
            status,
            TrivariateConstraintResultantStatus::UndecidedCoefficient
        );
    }
    assert!(r3.resultant.is_none() && r4.resultant.is_none());
    for status in [m3.status, m4.status] {
        assert_eq!(
            status,
            TrivariateConstraintSubresultantStatus::UndecidedCoefficient
        );
    }
    assert_eq!(
        pair.status,
        TrivariatePolynomialSystemSubresultantStatus::UndecidedCoefficient
    );
    assert!(
        m3.coefficients.is_empty() && m4.coefficients.is_empty() && pair.coefficients.is_empty()
    );
}

/// For u²+(1+δt)u+t and u−1 the final denominator cofactor is
/// −2−δt. Its degree is undecided despite both input degrees being
/// witnessed. Discard any maps already recovered from earlier rows.
#[test]
fn undecided_cofactor_degree() {
    let f = BivariatePolynomial::new(vec![
        vec![real(0), real(1), real(1)],
        vec![real(1), terminal_zero()],
    ]);
    let g = BivariatePolynomial::new(vec![vec![real(-1), real(1)]]);
    let report = linear_parameter_lifts_bivariate_polynomial_system(
        &f,
        &g,
        CurveResultantParameter::First,
        CurveIntersectionResultantConfig::default(),
    );
    assert_eq!(
        report.status,
        CurveIntersectionParameterLiftStatus::UndecidedCoefficient
    );
    assert!(report.maps.is_empty() && report.determinant_error.is_none());
}

/// At t=0 the equations tu−1 and tu−2 lose their linear terms.
/// The rank-one matrix gives a projected root at infinity. Neither
/// adjugate denominator can certify an affine value of u there.
#[test]
fn nullity_one_can_have_no_finite_lift() {
    let f = BivariatePolynomial::new(vec![vec![real(-1)], vec![real(0), real(1)]]);
    let g = BivariatePolynomial::new(vec![vec![real(-2)], vec![real(0), real(1)]]);
    let axis = CurveResultantParameter::First;
    let cfg = CurveIntersectionResultantConfig::default();
    let projection = resultant_bivariate_polynomial_system(&f, &g, axis, cfg);
    assert_eq!(
        projection.status,
        CurveIntersectionResultantStatus::Constructed
    );
    assert_eq!(projection.resultant_coefficients, [real(0), real(-1)]);
    let lift = linear_parameter_lifts_bivariate_polynomial_system(&f, &g, axis, cfg);
    assert_eq!(
        lift.status,
        CurveIntersectionParameterLiftStatus::Constructed
    );
    assert_eq!(lift.maps.len(), 2);
    for (map, (n, d)) in lift.maps.iter().zip([(-2, -1), (1, 1)]) {
        assert_eq!(map.numerator_coefficients, [real(n)]);
        assert_eq!(map.denominator_coefficients, [real(0), real(d)]);
    }
}

/// Against u², the constant coefficient of the first minor of
/// u²+tu+1+δt is −1−δt. An undecided degree cannot select a
/// component or certify that the inputs are coprime.
#[test]
fn undecided_component_degree() {
    let p = BivariatePolynomial::new(vec![
        vec![real(1), real(0), real(1)],
        vec![terminal_zero(), real(1)],
    ]);
    let q = BivariatePolynomial::new(vec![vec![real(0), real(0), real(1)]]);
    let report = parameter_component_bivariate_polynomial_system(
        &p,
        &q,
        CurveResultantParameter::First,
        CurveIntersectionResultantConfig::default(),
    );
    assert_eq!(
        report.status,
        BivariatePolynomialComponentStatus::UndecidedCoefficient
    );
    assert!(report.implicit_component.is_none() && report.reduced_equations.is_none());
    assert!(report.numerator_coefficients.is_empty() && report.denominator_coefficients.is_empty());
    assert!(report.determinant_error.is_none());
}
