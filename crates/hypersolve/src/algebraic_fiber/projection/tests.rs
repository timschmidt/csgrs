//! Exercise quotient projections, selection replay and resource refusals on both axes.

use super::*;
use crate::algebraic::AlgebraicRootValidationStatus;
use crate::algebraic_fiber::{
    AlgebraicFiberRootCountStatus, LocalAlgebraicField,
    count_bivariate_fiber_roots_at_algebraic_parameter,
    tests::{rational, real, represented_exact_root, represented_root},
};
use hyperlimit::{PredicatePolicy, compare_reals};
use std::cmp::Ordering;

/// Project the diagonal over a quadratic base and check its norm up to a nonzero scalar,
/// including both conjugate roots.
#[test]
fn quotient_ring_fiber_projection_retains_the_complete_norm_roots() {
    // For 2 alpha^2 - 1 = 0 and F(alpha, y) = y - alpha, the norm is a
    // nonzero scalar multiple of 2 y^2 - 1.
    let polynomial = BivariatePolynomial::new(vec![vec![real(0), real(1)], vec![real(-1)]]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            vec![real(-1), real(0), real(2)],
            rational(2, 3),
            rational(3, 4),
            policy,
        );
        let report = project_bivariate_fiber_at_algebraic_parameter(
            &polynomial,
            CurveResultantParameter::First,
            &alpha,
            8,
        );
        assert_eq!(report.status, AlgebraicFiberProjectionStatus::Constructed);
        assert_eq!(report.coefficients.len(), 3);
        assert_ne!(report.coefficients[0], Real::zero());
        assert_eq!(report.coefficients[1], Real::zero());
        assert_eq!(
            real(2) * report.coefficients[0].clone() + report.coefficients[2].clone(),
            Real::zero()
        );
    }
}

/// Project y - 2^40 α at α² = 2. A coefficient denial belongs to the visible
/// projection status and a larger scope must recover y² - 2^81.
#[test]
fn quotient_fiber_reports_nested_coefficient_denial() {
    use crate::work_budget::{WorkKind, with_coefficient_bit_limit};
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let root = represented_root(vec![real(-2), real(0), real(1)], real(1), real(2), policy);
        let polynomial =
            BivariatePolynomial::new(vec![vec![real(0), real(1)], vec![real(-(1_i64 << 40))]]);
        let run = || {
            project_bivariate_fiber_at_algebraic_parameter(
                &polynomial,
                CurveResultantParameter::First,
                &root,
                8,
            )
        };
        let denied = with_coefficient_bit_limit(24, || {
            let report = run();
            assert_eq!(
                report.status,
                AlgebraicFiberProjectionStatus::BudgetExhausted
            );
            assert!(report.coefficients.is_empty());
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::CoefficientGrowth
        );
        let retry = with_coefficient_bit_limit(128, run).result.unwrap();
        assert_eq!(retry.status, AlgebraicFiberProjectionStatus::Constructed);
        assert_eq!(
            retry.coefficients,
            [-real(2).powi_i64(81).unwrap(), real(0), real(1)]
        );
    }
}

/// Transpose the diagonal over irreducible and reducible carriers and compare projections. Replay
/// malformed selectors through both field admission and projection.
#[test]
fn quotient_ring_fiber_projection_shares_local_field_admission_in_both_orientations() {
    let retained_first =
        BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()], vec![real(-1)]]);
    let retained_second =
        BivariatePolynomial::new(vec![vec![Real::zero(), real(-1)], vec![Real::one()]]);

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for defining_polynomial in [
            vec![real(-1), Real::zero(), real(2)],
            vec![real(2), real(-1), real(-4), real(2)],
        ] {
            let retained_root =
                represented_root(defining_polynomial, rational(2, 3), rational(3, 4), policy);
            let first = project_bivariate_fiber_at_algebraic_parameter(
                &retained_first,
                CurveResultantParameter::First,
                &retained_root,
                8,
            );
            let second = project_bivariate_fiber_at_algebraic_parameter(
                &retained_second,
                CurveResultantParameter::Second,
                &retained_root,
                8,
            );
            assert_eq!(first.status, AlgebraicFiberProjectionStatus::Constructed);
            assert_eq!(second, first);
        }
    }

    let valid = represented_root(
        vec![real(-1), Real::zero(), real(2)],
        rational(2, 3),
        rational(3, 4),
        PredicatePolicy::STRICT,
    );
    let mut invalid_validation = valid.clone();
    invalid_validation.validation.status = AlgebraicRootValidationStatus::InvalidPolynomial;
    let mut nonunit = valid.clone();
    nonunit.interval.distinct_root_count = 2;
    let mut constant = valid;
    constant.polynomial_coefficients = vec![Real::one()];
    for invalid in [invalid_validation, nonunit, constant] {
        assert!(matches!(
            replay_local_algebraic_field_selection(&invalid),
            Err(LocalFieldError::InvalidEvidence)
        ));
        assert!(LocalAlgebraicField::new(&invalid, PredicatePolicy::STRICT).is_err());
        let report = project_bivariate_fiber_at_algebraic_parameter(
            &retained_first,
            CurveResultantParameter::First,
            &invalid,
            8,
        );
        assert_eq!(
            report.status,
            AlgebraicFiberProjectionStatus::InvalidEvidence
        );
        assert!(report.coefficients.is_empty());
    }
}

/// Refuse limits below the degree-ten base and verify the full norm polynomial at the exact
/// limit.
#[test]
fn quotient_ring_fiber_projection_obeys_an_explicit_degree_budget() {
    // For 2 alpha^10 - 1 = 0 and F(alpha, y) = y - alpha, the norm is a
    // nonzero scalar multiple of 2 y^10 - 1. Smaller explicit budgets must
    // reject the field before constructing the ten-dimensional quotient matrix.
    let polynomial = BivariatePolynomial::new(vec![vec![real(0), real(1)], vec![real(-1)]]);
    let mut defining_polynomial = vec![Real::zero(); 11];
    defining_polynomial[0] = real(-1);
    defining_polynomial[10] = real(2);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            defining_polynomial.clone(),
            rational(9, 10),
            Real::one(),
            policy,
        );
        for max_degree in [0, 1, 8, 9] {
            let bounded = project_bivariate_fiber_at_algebraic_parameter(
                &polynomial,
                CurveResultantParameter::First,
                &alpha,
                max_degree,
            );
            assert_eq!(
                bounded.status,
                AlgebraicFiberProjectionStatus::DegreeLimitExceeded {
                    degree: 10,
                    limit: max_degree
                }
            );
            assert!(bounded.coefficients.is_empty());
        }

        let projected = project_bivariate_fiber_at_algebraic_parameter(
            &polynomial,
            CurveResultantParameter::First,
            &alpha,
            10,
        );
        assert_eq!(
            projected.status,
            AlgebraicFiberProjectionStatus::Constructed
        );
        assert_eq!(projected.coefficients.len(), 11);
        assert!(matches!(
            compare_reals(
                &projected.coefficients[10],
                &Real::zero(),
                PredicatePolicy::STRICT
            )
            .value(),
            Some(Ordering::Less | Ordering::Greater)
        ));
        assert!(
            projected.coefficients[1..10]
                .iter()
                .all(|coefficient| coefficient == &Real::zero())
        );
        assert_eq!(
            real(2) * projected.coefficients[0].clone() + projected.coefficients[10].clone(),
            Real::zero()
        );
    }
}

/// Missing coefficients represent zero even if no scalar is stored.
/// Require the same norm on either axis and on both determinant paths.
#[test]
fn empty_grids_project_to_the_zero_polynomial_on_both_axes() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let quadratic =
            represented_root(vec![real(-2), real(0), real(1)], real(1), real(2), policy);
        for source in [quadratic, represented_exact_root(Real::pi(), policy)] {
            for axis in [
                CurveResultantParameter::First,
                CurveResultantParameter::Second,
            ] {
                for rows in [vec![vec![real(0)]], vec![vec![], vec![]], vec![]] {
                    let relation = BivariatePolynomial::new(rows);
                    let count = count_bivariate_fiber_roots_at_algebraic_parameter(
                        &relation,
                        axis,
                        &source,
                        &real(0),
                        &real(1),
                        policy,
                    );
                    assert_eq!(
                        count.status,
                        AlgebraicFiberRootCountStatus::IdenticallyZeroFiber
                    );
                    let report =
                        project_bivariate_fiber_at_algebraic_parameter(&relation, axis, &source, 2);
                    assert_eq!(report.status, AlgebraicFiberProjectionStatus::Constructed);
                    assert_eq!(report.coefficients, [real(0)]);
                }
            }
        }
    }
}

/// Invalid evidence precedes the dimension bound even for zero.
/// An enclosing promotion refusal prevents any selection replay.
#[test]
fn empty_grid_keeps_admission_and_work_failures() {
    use crate::work_budget::{WorkBudget, WorkKind, with_budget};
    let grid = BivariatePolynomial::new(vec![]);
    let source = represented_root(
        vec![real(-2), real(0), real(1)],
        real(1),
        real(2),
        PredicatePolicy::STRICT,
    );
    let mut invalid = source.clone();
    invalid.interval.lower = real(-2);
    for axis in [
        CurveResultantParameter::First,
        CurveResultantParameter::Second,
    ] {
        let project =
            |root, limit| project_bivariate_fiber_at_algebraic_parameter(&grid, axis, root, limit);
        let rejected = project(&invalid, 1);
        assert_eq!(
            rejected.status,
            AlgebraicFiberProjectionStatus::InvalidEvidence
        );
        assert!(rejected.coefficients.is_empty());
        let limited = project(&source, 1);
        assert_eq!(
            limited.status,
            AlgebraicFiberProjectionStatus::DegreeLimitExceeded {
                degree: 2,
                limit: 1
            }
        );
        assert!(limited.coefficients.is_empty());
        let denied = with_budget(WorkBudget::ZERO, || {
            let stopped = project(&source, 2);
            assert_eq!(
                stopped.status,
                AlgebraicFiberProjectionStatus::BudgetExhausted
            );
            assert!(stopped.coefficients.is_empty());
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        let retry = with_budget(
            WorkBudget {
                promotions: 1,
                refinements: 4096,
            },
            || project(&source, 2),
        );
        let report = retry.result.unwrap();
        assert_eq!(report.status, AlgebraicFiberProjectionStatus::Constructed);
        assert_eq!(report.coefficients, [real(0)]);
        assert_eq!(retry.usage.promotions, 1);
    }
}

/// At x = 1 the selected equation is 2(2y−1). The other root of
/// x²−1 makes it vanish identically, so the complete norm is zero
/// despite the single selected root in the open unit interval.
#[test]
fn zero_norm_does_not_prove_a_zero_selected_fiber() {
    let source = represented_root(
        vec![real(-1), real(0), real(1)],
        real(0),
        real(2),
        PredicatePolicy::STRICT,
    );
    for (axis, rows) in [
        (
            CurveResultantParameter::First,
            vec![vec![real(-1), real(2)], vec![real(-1), real(2)]],
        ),
        (
            CurveResultantParameter::Second,
            vec![vec![real(-1), real(-1)], vec![real(2), real(2)]],
        ),
    ] {
        let relation = BivariatePolynomial::new(rows);
        let report = project_bivariate_fiber_at_algebraic_parameter(&relation, axis, &source, 2);
        assert_eq!(report.status, AlgebraicFiberProjectionStatus::Constructed);
        assert_eq!(report.coefficients, [real(0)]);
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let count = count_bivariate_fiber_roots_at_algebraic_parameter(
                &relation,
                axis,
                &source,
                &real(0),
                &real(1),
                policy,
            );
            assert_eq!(count.status, AlgebraicFiberRootCountStatus::Counted);
            assert_eq!(count.distinct_root_count, Some(1));
        }
    }
}
