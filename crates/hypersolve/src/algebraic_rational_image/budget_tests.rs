//! Promotion and refinement accounting across selected image maps, caches and arithmetic.

use super::*;
use crate::work_budget::{WorkBudget, WorkKind, with_budget};
use crate::{AlgebraicRootBinaryTransformStatus, SymbolId, transform_algebraic_roots_binary};

/// Wrap an upstream one-root interval with fixed source identifiers and replay its local evidence.
fn root(coefficients: &[i64], lower: Real, upper: Real) -> AlgebraicRootRepresentation {
    let mut root = AlgebraicRootRepresentation {
        constraint_index: 2,
        symbol: SymbolId(3),
        interval_index: 4,
        polynomial_coefficients: coefficients.iter().copied().map(Real::from).collect(),
        interval: IsolatedRootInterval {
            lower,
            upper,
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport {
            status: AlgebraicRootValidationStatus::Valid,
            message: None,
        },
    };
    root.validation = validate_algebraic_root_representation(&root, PredicatePolicy::STRICT);
    assert!(root.is_valid());
    root
}

/// Form an exact rational endpoint for the separate √2 and √3 isolators.
fn fraction(numerator: i64, denominator: u64) -> Real {
    Rational::fraction(numerator, denominator).unwrap().into()
}

/// An exhausted or budgeted attempt leaves elimination uncached. After unrestricted
/// construction the same carrier serves both conjugates without charging another promotion.
#[test]
fn rational_map_budget_failure_cannot_poison_elimination_or_later_selected_roots() {
    let positive = root(&[0, -2, 0, 1], Real::one(), Real::from(2));
    let negative = root(&[0, -2, 0, 1], Real::from(-2), Real::from(-1));
    let numerator = [Real::zero(), Real::one(), Real::one()];
    let denominator = [Real::one()];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let expected =
            transform_algebraic_root_rational_image(&positive, &numerator, &denominator, policy);
        assert_eq!(
            expected.status,
            AlgebraicRootRationalImageStatus::Transformed
        );
        let map = AlgebraicRootRationalMap::new(
            positive.polynomial_coefficients.clone(),
            numerator.to_vec(),
            denominator.to_vec(),
            policy,
        );
        let denied = with_budget(
            WorkBudget {
                refinements: 4096,
                promotions: 0,
            },
            || {
                let report = map.transform(&positive);
                assert_eq!(
                    report.status,
                    AlgebraicRootRationalImageStatus::BudgetExhausted
                );
                assert!(report.representation.is_none());
                assert!(report.numerator_image.is_none());
                assert!(report.denominator_image.is_none());
                assert!(report.quotient.is_none());
            },
        );
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        assert_eq!(denied.usage.promotions, 0);
        assert!(map.resultant_polynomial.get().is_none());

        let retry = with_budget(
            WorkBudget {
                refinements: 4096,
                promotions: 1,
            },
            || map.transform(&positive),
        );
        assert_eq!(retry.result.unwrap(), expected);
        assert_eq!(retry.usage.promotions, 1);
        assert!(map.resultant_polynomial.get().is_none());

        assert_eq!(map.transform(&positive), expected);
        // Multiplying the three linear image factors yields y(y²−4y+2).
        let eliminant = map.resultant_polynomial.get().unwrap();
        assert_eq!(eliminant.len(), 4);
        assert_eq!(eliminant[0], Real::zero());
        assert_ne!(eliminant[3], Real::zero());
        assert_eq!(eliminant[1], &eliminant[3] * Real::from(2));
        assert_eq!(eliminant[2], &eliminant[3] * Real::from(-4));
        let radical = Real::from(2).sqrt().unwrap();
        for (source, selected_value) in [
            (&positive, Real::from(2) + &radical),
            (&negative, Real::from(2) - &radical),
        ] {
            let expected =
                transform_algebraic_root_rational_image(source, &numerator, &denominator, policy);
            let cached = with_budget(
                WorkBudget {
                    refinements: 4096,
                    promotions: 0,
                },
                || map.transform(source),
            );
            let report = cached.result.unwrap();
            assert_eq!(report, expected);
            // At the selected roots, x²+x equals 2±√2. The cached polynomial
            // is shared, but the isolator must still contain the chosen image.
            let image = report.representation.unwrap();
            assert_eq!(
                compare_reals(
                    &image.interval.lower,
                    &selected_value,
                    PredicatePolicy::STRICT
                )
                .value(),
                Some(Ordering::Less)
            );
            assert_eq!(
                compare_reals(
                    &selected_value,
                    &image.interval.upper,
                    PredicatePolicy::STRICT
                )
                .value(),
                Some(Ordering::Less)
            );
            assert_eq!(cached.usage.promotions, 0);
        }
    }
}

/// The first nested elimination spends the parent's sole promotion. A subsequent
/// denial also reaches a constant map until a fresh outer budget permits retry.
#[test]
fn polynomial_images_share_nested_promotion_limits_and_retry_exactly() {
    let source = root(&[-2, 0, 1], Real::one(), Real::from(2));
    let image = [Real::zero(), Real::one(), Real::one()];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let transform = || transform_algebraic_root_polynomial_image(&source, &image, policy);
        let expected = transform();
        assert_eq!(
            expected.status,
            AlgebraicRootPolynomialImageStatus::Transformed
        );
        let nested = with_budget(
            WorkBudget {
                refinements: 4096,
                promotions: 1,
            },
            || {
                let first = with_budget(
                    WorkBudget {
                        refinements: 4096,
                        promotions: 4,
                    },
                    transform,
                );
                assert_eq!(first.result.unwrap(), expected);
                let denied = transform();
                assert_eq!(
                    denied.status,
                    AlgebraicRootPolynomialImageStatus::BudgetExhausted
                );
                assert!(denied.representation.is_none());
                let constant =
                    transform_algebraic_root_polynomial_image(&source, &[Real::one()], policy);
                assert_eq!(
                    constant.status,
                    AlgebraicRootPolynomialImageStatus::BudgetExhausted
                );
                assert!(constant.representation.is_none());
            },
        );
        assert_eq!(
            nested.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        assert_eq!(nested.usage.promotions, 1);
        let retry = with_budget(
            WorkBudget {
                refinements: 4096,
                promotions: 1,
            },
            transform,
        );
        assert_eq!(retry.result.unwrap(), expected);
    }
}

/// Two nonlinear coordinates share one promotion budget in input order.
/// A fresh two-promotion scope completes both reports after a one-promotion denial.
#[test]
fn shared_denominator_batch_charges_both_component_images() {
    let source = root(&[0, -2, 0, 1], Real::one(), Real::from(2));
    let first = [Real::zero(), Real::one(), Real::one()];
    let second = [Real::zero(), -Real::one(), Real::one()];
    let denominator = [Real::one()];
    let budget = |promotions| WorkBudget {
        promotions,
        refinements: 4096,
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let expected = [&first, &second].map(|numerator| {
            let run = with_budget(budget(1), || {
                transform_algebraic_root_rational_image(&source, numerator, &denominator, policy)
            });
            assert_eq!(run.usage.promotions, 1);
            let report = run.result.unwrap();
            assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
            report
        });
        let batch = || {
            transform_algebraic_root_rational_images(
                &source,
                [&first, &second],
                &denominator,
                policy,
            )
        };
        let denied = with_budget(budget(1), || {
            let [completed, refused] = batch();
            assert_eq!(completed, expected[0]);
            assert_eq!(
                refused.status,
                AlgebraicRootRationalImageStatus::BudgetExhausted
            );
            assert!(refused.representation.is_none());
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        let retry = with_budget(budget(2), batch);
        assert_eq!(retry.usage.promotions, 2);
        assert_eq!(retry.result.unwrap(), expected);
    }
}

/// Propagate each denied work kind through all four binary operations on √2
/// and √3, and recover the original image with sufficient work.
#[test]
fn binary_images_report_promotion_and_refinement_exhaustion_through_arithmetic() {
    let left = root(&[-2, 0, 1], fraction(7, 5), fraction(3, 2));
    let right = root(&[-3, 0, 1], fraction(17, 10), fraction(9, 5));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for operation in [
            AlgebraicRootArithmeticOp::Add,
            AlgebraicRootArithmeticOp::Subtract,
            AlgebraicRootArithmeticOp::Multiply,
            AlgebraicRootArithmeticOp::Divide,
        ] {
            let transform = || transform_algebraic_roots_binary(&left, &right, operation, policy);
            let expected = transform();
            assert_eq!(
                expected.status,
                AlgebraicRootBinaryTransformStatus::Transformed
            );
            for (budget, kind) in [
                (
                    WorkBudget {
                        refinements: 4096,
                        promotions: 0,
                    },
                    WorkKind::AlgebraicPromotion,
                ),
                (
                    WorkBudget {
                        refinements: 0,
                        promotions: 1,
                    },
                    WorkKind::RootRefinement,
                ),
            ] {
                let denied = with_budget(budget, || {
                    let report = transform();
                    assert_eq!(
                        report.status,
                        AlgebraicRootBinaryTransformStatus::BudgetExhausted
                    );
                    assert!(report.representation.is_none());
                });
                assert_eq!(denied.result.unwrap_err().kind(), kind);
                let arithmetic = with_budget(budget, || {
                    let report = arithmetic_algebraic_root_representations(
                        &left,
                        Some(&right),
                        operation,
                        policy,
                    );
                    assert_eq!(
                        report.status,
                        AlgebraicRootArithmeticStatus::BudgetExhausted
                    );
                    assert!(report.exact_result.is_none());
                    assert!(report.result_representation.is_none());
                });
                assert_eq!(arithmetic.result.unwrap_err().kind(), kind);
            }
            let retry = with_budget(
                WorkBudget {
                    refinements: 4096,
                    promotions: 1,
                },
                transform,
            );
            assert_eq!(retry.result.unwrap(), expected);
        }
    }
}

/// On the positive √2 selector, the maps 7, 1+x and x² require zero charged
/// promotions and refinements through both polynomial and rational entry points.
#[test]
fn algebraic_image_budget_preserves_zero_cost_exact_and_affine_paths() {
    let source = root(&[-2, 0, 1], Real::one(), Real::from(2));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for image in [
            vec![Real::from(7)],
            vec![Real::one(), Real::one()],
            vec![Real::zero(), Real::zero(), Real::one()],
        ] {
            let expected = transform_algebraic_root_polynomial_image(&source, &image, policy);
            assert_eq!(
                expected.status,
                AlgebraicRootPolynomialImageStatus::Transformed
            );
            let bounded = with_budget(WorkBudget::ZERO, || {
                transform_algebraic_root_polynomial_image(&source, &image, policy)
            });
            assert_eq!(bounded.result.unwrap(), expected);
            let expected =
                transform_algebraic_root_rational_image(&source, &image, &[Real::one()], policy);
            assert_eq!(
                expected.status,
                AlgebraicRootRationalImageStatus::Transformed
            );
            let bounded = with_budget(WorkBudget::ZERO, || {
                transform_algebraic_root_rational_image(&source, &image, &[Real::one()], policy)
            });
            assert_eq!(bounded.result.unwrap(), expected);
        }
    }
}

/// The denominator (x−1)²+1 is positive. A zero refinement budget stops its
/// domain proof before any numerator image is published, and a fresh budget completes.
#[test]
fn rational_image_domain_refinement_exhaustion_stops_before_elimination() {
    let source = root(&[-2, 0, 1], Real::one(), Real::from(2));
    let numerator = [Real::one()];
    let denominator = [Real::from(2), Real::from(-2), Real::one()];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let transform =
            || transform_algebraic_root_rational_image(&source, &numerator, &denominator, policy);
        let expected = transform();
        assert_eq!(
            expected.status,
            AlgebraicRootRationalImageStatus::Transformed
        );
        let denied = with_budget(WorkBudget::ZERO, || {
            let report = transform();
            assert_eq!(
                report.status,
                AlgebraicRootRationalImageStatus::BudgetExhausted
            );
            assert!(report.representation.is_none());
            assert!(report.numerator_image.is_none());
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let retry = with_budget(
            WorkBudget {
                refinements: 4096,
                promotions: 1,
            },
            transform,
        );
        assert_eq!(retry.result.unwrap(), expected);
    }
}

/// The cold cache belongs to the equation, but each thread must
/// select its own value 2±√2 before and after the shared promotion.
#[cfg(not(target_family = "wasm"))]
#[test]
fn concurrent_map_selections_preserve_each_conjugate() {
    use std::sync::Barrier;
    let positive = root(&[0, -2, 0, 1], Real::one(), Real::from(2));
    let negative = root(&[0, -2, 0, 1], Real::from(-2), Real::from(-1));
    let numerator = [Real::zero(), Real::one(), Real::one()];
    let denominator = [Real::one()];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let map = AlgebraicRootRationalMap::new(
            positive.polynomial_coefficients.clone(),
            numerator.to_vec(),
            denominator.to_vec(),
            policy,
        );
        let start = Barrier::new(4);
        std::thread::scope(|scope| {
            for source in [&positive, &negative, &negative, &positive] {
                let map = &map;
                let start = &start;
                scope.spawn(move || {
                    start.wait();
                    let report = map.transform(source);
                    assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
                    let image = report.representation.unwrap();
                    let radical = Real::from(2).sqrt().unwrap();
                    let expected =
                        if crate::test_support::real_order(&source.interval.lower, &Real::zero())
                            .is_gt()
                        {
                            Real::from(2) + radical
                        } else {
                            Real::from(2) - radical
                        };
                    assert!(
                        crate::test_support::real_order(&image.interval.lower, &expected).is_lt()
                            && crate::test_support::real_order(&expected, &image.interval.upper)
                                .is_le()
                    );
                    assert_eq!(
                        polynomial_vanishes_at_owned_root(
                            &image.polynomial_coefficients,
                            &[Real::from(2), Real::from(-4), Real::one()],
                            &image.interval,
                            policy
                        ),
                        Ok(true)
                    );
                    let warm = with_budget(
                        WorkBudget {
                            refinements: 4096,
                            promotions: 0,
                        },
                        || map.transform(source),
                    );
                    assert_eq!(warm.usage.promotions, 0);
                    assert_eq!(warm.result.unwrap().representation, Some(image));
                });
            }
        });
    }
}
