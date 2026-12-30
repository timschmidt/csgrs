//! Reservation failures in rational integrals and their coefficient systems.

use super::*;
use crate::storage::{interrupt_workspace_for, refuse_workspace_for};

/// Match d(t/Q^(k−1))/dt for Q = 1+t². The endpoints give 1/2
/// and 1/8. Refuse every augmented row before the exact retry.
#[test]
fn quadratic_system_storage() {
    let q = [r!(1), r!(0), r!(1)];
    for (power, leading, expected) in [(2, -1, r!(1 / 2)), (4, -5, r!(1 / 8))] {
        let numerator = [r!(1), r!(0), Real::from(leading)];
        let query = || {
            integrate_polynomial_over_weight_power(
                &numerator,
                &q,
                power,
                &CurveContext::STRICT,
                &mut RationalQuadraticAreaIntegralCache::default(),
            )
        };
        let dimension = 2 * power;
        for row in 0..dimension {
            assert_eq!(
                interrupt_workspace_for::<Real, _>(dimension + 1, row, None, query),
                Err(CurveError::StorageUnavailable)
            );
        }
        assert_eq!(query(), Ok(Some(expected)));
    }
}

/// A double pole at −1 gives a two-column partial fraction system
/// and an exact half on the unit interval.
#[test]
fn factored_system_storage() {
    let query = || {
        integrate_polynomial_over_factored_power(
            &[r!(1)],
            &[r!(1), r!(1)],
            2,
            &[ExactPolynomialFactor::Linear {
                root: r!(-1),
                multiplicity: 1,
            }],
            &CurveContext::STRICT,
            &mut RationalQuadraticAreaIntegralCache::default(),
        )
    };
    assert!(matches!(
        refuse_workspace_for::<(PartialFractionIntegral, Vec<Real>), _>(2, query),
        Err(CurveError::StorageUnavailable)
    ));
    for row in 0..2 {
        assert_eq!(
            interrupt_workspace_for::<Real, _>(3, row, None, query),
            Err(CurveError::StorageUnavailable)
        );
    }
    assert_eq!(query(), Ok(Some(r!(1 / 2))));
}

/// The first pivot in the basis (t, 1) needs a row swap. Require the
/// coefficients of 3+2t in that order and reject a singular basis.
#[test]
fn pivot_and_solution_storage() {
    let basis = [&[r!(0), r!(1)][..], &[r!(1)][..]];
    let solve =
        || solve_exact_linear_system(basis.into_iter(), &[r!(3), r!(2)], &CurveContext::STRICT);
    assert_eq!(
        refuse_workspace_for::<Vec<Real>, _>(2, solve),
        Err(CurveError::StorageUnavailable)
    );
    assert_eq!(
        refuse_workspace_for::<Real, _>(2, solve),
        Err(CurveError::StorageUnavailable)
    );
    // Cancel in the last augmented row and when allocating the solution.
    for (width, skip) in [(3, 1), (2, 0)] {
        let token = crate::CancellationToken::new();
        let attempt = hypersolve::work_budget::with_cancellable_budget(
            crate::WorkBudget::UNLIMITED,
            &token,
            || {
                assert_eq!(
                    interrupt_workspace_for::<Real, _>(width, skip, Some(token.clone()), solve),
                    Err(CurveError::UncertainFiniteCurveProjection {
                        reason: crate::UncertaintyReason::BudgetExhausted,
                    })
                );
            },
        );
        assert_eq!(
            attempt.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
    }
    assert_eq!(solve(), Ok(Some(vec![r!(2), r!(3)])));
    assert_eq!(
        solve_exact_linear_system([basis[0]; 2].into_iter(), &[r!(1)], &CurveContext::STRICT),
        Ok(None)
    );
}

/// Divide t² + 1 by t + 1. The quotient is t − 1 and the remainder
/// is two. Preserve the short numerator and the high zero in 1 − 1.
#[test]
fn division_and_subtraction_storage() {
    let n = [r!(1), r!(0), r!(1)];
    let d = [r!(1), r!(1)];
    let divide = || polynomial_division(&n, &d, &CurveContext::STRICT);
    for len in [2, 3] {
        assert_eq!(
            refuse_workspace_for::<Real, _>(len, divide),
            Err(CurveError::StorageUnavailable)
        );
    }
    assert_eq!(divide(), Ok(Some((vec![r!(-1), r!(1)], vec![r!(2)]))));
    let short = || polynomial_division(&d, &n, &CurveContext::STRICT);
    assert_eq!(
        refuse_workspace_for::<Real, _>(2, short),
        Err(CurveError::StorageUnavailable)
    );
    assert_eq!(short(), Ok(Some((vec![], d.to_vec()))));
    let subtract = || polynomial_difference(&d, &d);
    assert_eq!(
        refuse_workspace_for::<Real, _>(2, subtract),
        Err(CurveError::StorageUnavailable)
    );
    assert_eq!(subtract().unwrap(), [r!(0), r!(0)]);
}

/// Both 1/(1+t)² and 1/(1+t)⁴ have polynomial antiderivatives
/// in the reciprocal variable. Refuse each Laurent shift row.
#[test]
fn laurent_shift_storage() {
    for (q, expected) in [
        ([r!(1), r!(1), r!(0)], r!(1 / 2)),
        ([r!(1), r!(2), r!(1)], r!(7 / 24)),
    ] {
        let compute = || {
            integrate_polynomial_over_quadratic_square(
                &[r!(1)],
                &q,
                &CurveContext::STRICT,
                &mut RationalQuadraticAreaIntegralCache::default(),
            )
        };
        assert_eq!(
            refuse_workspace_for::<Real, _>(1, compute),
            Err(CurveError::StorageUnavailable)
        );
        assert_eq!(compute(), Ok(Some(expected)));
    }
}

/// The cubic Q = 1+t+t³ has no rational roots. The derivative of
/// t/Q integrates to 1/3. A failed system must not fall through to
/// a different primitive or return an unsupported reduction.
#[test]
fn cubic_system_storage() {
    let compute = || {
        integrate_polynomial_over_cubic_power(
            &[r!(1), r!(0), r!(0), r!(-2)],
            &[r!(1), r!(1), r!(0), r!(1)],
            2,
            &CurveContext::STRICT,
            &mut RationalQuadraticAreaIntegralCache::default(),
        )
    };
    for skip in 0..2 {
        assert_eq!(
            interrupt_workspace_for::<Vec<Real>, _>(6, skip, None, compute),
            Err(CurveError::StorageUnavailable)
        );
    }
    for row in 0..6 {
        assert_eq!(
            interrupt_workspace_for::<Real, _>(7, row, None, compute),
            Err(CurveError::StorageUnavailable)
        );
    }
    assert_eq!(compute(), Ok(Some(r!(1 / 3))));
}

/// Match the derivatives of t/Q or t/Q³, then the inverse eighth
/// power of 1+t. Comparing the repeated quadratic with 1/8 requires
/// semantic equality because the reduction retains a symbolic sum.
#[cfg(feature = "dispatch-trace")]
#[test]
fn rational_reduction_dispatch() {
    use hyperreal::dispatch_trace as trace;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (q, n, power, expected, products) in [
            (&[1, 0, 1][..], &[1, 0, -1][..], 2, r!(1 / 2), 79),
            (&[1, 0, 1], &[1, 0, -5], 4, r!(1 / 8), 471),
            (&[1, 1, 0, 1], &[1, 0, 0, -2], 2, r!(1 / 3), 285),
            (&[1, 4, 6, 4, 1], &[1], 2, r!(127 / 896), 761),
            (&[1, 0, 2, 0, 1], &[1, 0, -5], 2, r!(1 / 8), 629),
        ] {
            let q = q.iter().copied().map(Real::from).collect::<Vec<_>>();
            let n = n.iter().copied().map(Real::from).collect::<Vec<_>>();
            trace::reset();
            let result = trace::with_recording(|| {
                integrate_polynomial_over_weight_power(
                    &n,
                    &q,
                    power,
                    &policy,
                    &mut RationalQuadraticAreaIntegralCache::default(),
                )
            })
            .unwrap()
            .unwrap();
            let recorded = trace::take_trace();
            assert_eq!(
                recorded.path_count("real", "mul", "exact-rational"),
                products
            );
            assert_eq!(recorded.correlation_summary().approximation_events, 0);
            assert_eq!(
                result.certified_eq_until(&expected, -128).as_bool(),
                Some(true)
            );
        }
    }
}

/// Factor (t+1)³ and (t+1)²(t+2). Refusing the factor list must
/// preserve the distinction between unavailable storage and no split.
#[test]
fn repeated_cubic_storage() {
    for (q, expected) in [
        ([1, 3, 3, 1], &[(-1, 3)][..]),
        ([2, 5, 4, 1], &[(-1, 2), (-2, 1)][..]),
    ] {
        let polynomial = q.map(Real::from);
        let compute = || repeated_cubic_linear_factors(&polynomial, &CurveContext::STRICT);
        assert!(matches!(
            refuse_workspace_for::<ExactPolynomialFactor, _>(expected.len(), compute),
            Err(CurveError::StorageUnavailable)
        ));
        let factors = compute().unwrap().unwrap();
        assert_eq!(factors.len(), expected.len());
        for (factor, &(value, count)) in factors.iter().zip(expected) {
            let ExactPolynomialFactor::Linear { root, multiplicity } = factor else {
                panic!("expected a linear factor")
            };
            assert_eq!(root, &Real::from(value));
            assert_eq!(*multiplicity, count);
        }
    }
}

/// The quartic (t²+1)(t²+2) splits into two distinct monic quadratics.
/// Require both after refusing the cubic resolvent. Reject a multiplicity
/// too large to count the coefficients of a powered quadratic.
#[test]
fn quartic_resolvent_storage() {
    let q = [2, 0, 3, 0, 1].map(Real::from);
    let compute = || exact_irreducible_quadratic_pair_factors(&q, &CurveContext::STRICT);
    assert!(matches!(
        refuse_workspace_for::<Real, _>(4, compute),
        Err(CurveError::StorageUnavailable)
    ));
    let pair = compute().unwrap().unwrap();
    for constant in [r!(1), r!(2)] {
        assert!(pair.iter().any(|f| matches!(f,
            ExactPolynomialFactor::IrreducibleQuadratic {denominator, multiplicity: 1}
                if denominator == &[constant.clone(), r!(0), r!(1)])));
    }
    let overflow = ExactPolynomialFactor::IrreducibleQuadratic {
        denominator: [r!(1), r!(0), r!(1)],
        multiplicity: usize::MAX,
    };
    assert_eq!(overflow.degree_with_multiplicity(), None);
}
