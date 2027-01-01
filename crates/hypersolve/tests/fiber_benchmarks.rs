//! Mutate one part of a successful fiber report at a time. Matching totals
//! must not hide a different selection, weaker certainty or a lost quotient.

#[path = "../benches/support/fiber_checks.rs"]
mod fiber_checks;

use fiber_checks::{checked_count, checked_image, checked_line, checked_quadratic};
use hyperreal::Real;
use hypersolve::{
    AlgebraicFiberPolynomialImageProjectionConfig, AlgebraicRootRepresentation,
    BivariatePolynomial, BivariatePolynomialComponentReport, CurveIntersectionResultantConfig,
    CurveResultantParameter::{First, Second},
    PredicateCertainty, PredicatePolicy, count_bivariate_fiber_roots_at_algebraic_parameter,
    parameter_component_bivariate_polynomial_system, project_algebraic_fiber_polynomial_image,
};

/// In the fiber y = x at x = 1, only the second interval contains the root.
/// Swapping the reports leaves their sum unchanged.
#[test]
fn each_interval_needs_its_own_certified_count() {
    let base = AlgebraicRootRepresentation::from_exact_value(&Real::one()).unwrap();
    let line = BivariatePolynomial::new(vec![vec![0.into(), 1.into()], vec![(-1).into()]]);
    let [mut empty, mut occupied] = [(-2, 0), (0, 2)].map(|(lo, hi)| {
        count_bivariate_fiber_roots_at_algebraic_parameter(
            &line,
            First,
            &base,
            &Real::from(lo),
            &Real::from(hi),
            PredicatePolicy::STRICT,
        )
    });
    assert_eq!(checked_count(&empty, 0), Ok(0));
    assert_eq!(checked_count(&occupied, 1), Ok(1));
    assert!(checked_count(&occupied, 0).is_err());
    assert!(checked_count(&empty, 1).is_err());
    empty.distinct_root_count = None;
    assert!(checked_count(&empty, 0).is_err());
    occupied.certainty = PredicateCertainty::Approximate;
    assert!(checked_count(&occupied, 1).is_err());
}

/// At u = √2, (1 + u)(1 + z) has the single image z = −1. Keep the
/// same two global coefficients while corrupting local evidence.
#[test]
fn global_image_does_not_replace_local_evidence() {
    let base =
        AlgebraicRootRepresentation::from_exact_value(&Real::from(2).sqrt().unwrap()).unwrap();
    let line = BivariatePolynomial::new(vec![vec![0.into(), 1.into()], vec![(-1).into()]]);
    let image = BivariatePolynomial::new(vec![vec![1.into(), 1.into()], vec![1.into(), 1.into()]]);
    let valid = project_algebraic_fiber_polynomial_image(
        &line,
        First,
        &image,
        Second,
        &base,
        AlgebraicFiberPolynomialImageProjectionConfig {
            max_fiber_degree: 1,
            max_retained_degree: 2,
            max_image_degree_bound: 1,
        },
        PredicatePolicy::STRICT,
    );
    assert_eq!(checked_image(&valid), Ok(2), "{valid:?}");
    for change in 0..7 {
        let mut report = valid.clone();
        match change {
            0 => report.certainty = PredicateCertainty::Approximate,
            1 => report.retained_relation = None,
            2 => report.retained_relation.as_mut().unwrap().coefficients[0][1] = 2.into(),
            3 => report.identically_zero_fiber_factor = Some(line.clone()),
            4 => report.image_degree_bound = 2,
            5 => report.fiber_degree = 0,
            _ => report.coefficients[0] = 2.into(),
        }
        assert!(checked_image(&report).is_err(), "change {change}");
    }
}

/// Plant a factor in two equations with coprime and distinguishable
/// cofactors. Keep the actual equations so each division can be replayed.
fn component(
    factor: &BivariatePolynomial,
) -> ([BivariatePolynomial; 2], BivariatePolynomialComponentReport) {
    let equations = [
        BivariatePolynomial::new(vec![vec![1.into(), 1.into()], vec![1.into()]]),
        BivariatePolynomial::new(vec![vec![2.into(), 2.into()], vec![(-1).into()]]),
    ]
    .map(|other| factor.product(&other).unwrap());
    let report = parameter_component_bivariate_polynomial_system(
        &equations[0],
        &equations[1],
        First,
        CurveIntersectionResultantConfig {
            min_precision: -512,
            max_resultant_degree: 64,
        },
    );
    (equations, report)
}

/// An altered line or stale final cofactor can keep the same numerator length.
/// Even a different allowed line needs its own exact quotients.
#[test]
fn line_checks_bind_both_axes_and_both_residuals() {
    let factor = BivariatePolynomial::new(vec![vec![0.into(), 1.into()], vec![(-1).into()]]);
    let (equations, valid) = component(&factor);
    let inputs = equations.each_ref();
    assert_eq!(checked_line(&valid, inputs), Ok(2), "{valid:?}");
    for change in 0..9 {
        let mut report = valid.clone();
        match change {
            0 => report.denominator_coefficients.clear(),
            1 => report.denominator_coefficients[0] = Real::zero(),
            2 => report.numerator_coefficients[0] += Real::one(),
            3 => report.retained_parameter = Second,
            4 => report.lifted_parameter = First,
            5 => report.reduced_equations = None,
            6 | 7 => {
                report.reduced_equations.as_mut().unwrap()[change - 6].coefficients[0][0] +=
                    Real::one()
            }
            _ => {
                let d = &report.denominator_coefficients[0];
                report.numerator_coefficients = vec![d.clone(), -d];
            }
        }
        assert!(checked_line(&report, inputs).is_err(), "change {change}");
    }
}

/// The extractor can normalize y² − xy − 1 by a nonzero scalar. Accept
/// the matching pair of scaled cofactors and reject a stale or swapped pair.
#[test]
fn implicit_checks_require_the_planted_factor_and_its_scale() {
    let factor = BivariatePolynomial::new(vec![
        vec![(-1).into(), 0.into(), 1.into()],
        vec![0.into(), (-1).into()],
    ]);
    let (equations, valid) = component(&factor);
    let check = |report: &BivariatePolynomialComponentReport| {
        checked_quadratic(report, First, &factor, equations.each_ref())
    };
    assert_eq!(check(&valid), Ok(5));
    for change in 0..6 {
        let mut report = valid.clone();
        let support = report.implicit_component.as_mut().unwrap();
        match change {
            0 => support.coefficients[0][0] += Real::one(),
            1 => support.coefficients[1][1] = Real::zero(),
            2 => report.reduced_equations = None,
            3 => report.reduced_equations.as_mut().unwrap().swap(0, 1),
            4 => report.denominator_coefficients.push(1.into()),
            _ => {
                for c in support.coefficients.iter_mut().flatten() {
                    *c = -&*c;
                }
            }
        }
        assert!(check(&report).is_err(), "change {change}");
    }
}
