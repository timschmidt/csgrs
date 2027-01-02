//! Endpoint ownership in the independent-root resultant and its arithmetic consumer.

#[path = "support/represented_roots.rs"]
mod represented_roots;

use hyperreal::Real;
use hypersolve::work_budget::{
    CancellationToken, WorkBudget, WorkKind, with_budget, with_cancellable_budget,
};
use hypersolve::{
    AlgebraicRootArithmeticOp::{self, Add, Divide, Multiply, Subtract},
    AlgebraicRootArithmeticStatus, AlgebraicRootBinaryTransformStatus, AlgebraicRootRepresentation,
    PredicatePolicy, arithmetic_algebraic_root_representations, transform_algebraic_roots_binary,
};
use hypersolve::{
    AlgebraicRootPolynomialImageStatus, AlgebraicRootRationalImageStatus, SymbolId,
    transform_algebraic_root_polynomial_image, transform_algebraic_root_rational_image,
};
use represented_roots::{assert_selects, exact, int, point_isolator, q, root};

/// Check the selected value independently of the defining resultant. The
/// consumer also routes two unwitnessed, independent operands through it.
fn check_image(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
    op: AlgebraicRootArithmeticOp,
    expected: Real,
) {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let report = transform_algebraic_roots_binary(left, right, op, policy);
        assert_eq!(
            report.status,
            AlgebraicRootBinaryTransformStatus::Transformed,
            "{report:?}"
        );
        let image = report.representation.unwrap();
        assert_selects(&image, &expected);
        assert_eq!(image.exact_point_witness(), Some(&expected));
        if left.exact_point_witness().is_none() && right.exact_point_witness().is_none() {
            let arithmetic =
                arithmetic_algebraic_root_representations(left, Some(right), op, policy);
            assert_eq!(
                arithmetic.status,
                AlgebraicRootArithmeticStatus::ComputedRepresentation
            );
            assert_selects(&arithmetic.result_representation.unwrap(), &expected);
        }
    }
}

/// x(x−1) on (0,1] selects 1. Reversing its bounds makes −1 the
/// attained minimum. The other resultant root 0 belongs to the excluded end.
#[test]
fn subtraction_keeps_the_owned_upper_source_root() {
    let one = root(&[0, -1, 1], int(0), int(1));
    check_image(&point_isolator(&[0, 1], int(0)), &one, Subtract, int(-1));
}

/// Multiplication by a negative point reverses the selected partition in either order.
#[test]
fn negative_multiplier_preserves_the_owned_root() {
    let one = root(&[0, -1, 1], int(0), int(1));
    let negative = point_isolator(&[1, 1], int(-1));
    check_image(&negative, &one, Multiply, int(-1));
    check_image(&one, &negative, Multiply, int(-1));
}

/// Both negative upper endpoints are selected. Their product is the minimum,
/// even though the product of the excluded lower endpoints is also a root.
#[test]
fn product_of_negative_partitions_owns_the_minimum() {
    let a = root(&[2, 3, 1], int(-2), int(-1));
    let b = root(&[6, 5, 1], int(-3), int(-2));
    check_image(&a, &b, Multiply, int(2));
}

/// A zero selected at the upper endpoint annihilates an interior factor.
/// The excluded conjugate −1 would instead give a positive product.
#[test]
fn zero_extremum_does_not_require_two_endpoint_roots() {
    let zero = root(&[0, 1, 1], int(-1), int(0));
    let negative = root(&[2, 1], int(-3), int(-1));
    check_image(&zero, &negative, Multiply, int(0));
    check_image(&negative, &zero, Multiply, int(0));
    check_image(&zero, &negative, Divide, int(0));
}

/// The reciprocal of the selected 2 is 1/2. The reciprocal of the
/// excluded lower root 1 must never be returned as the image.
#[test]
fn quotient_reverses_the_denominator_partition() {
    let two = root(&[2, -3, 1], int(1), int(2));
    check_image(&point_isolator(&[-1, 1], int(1)), &two, Divide, q(1, 2));
}

/// Explicit witnesses own their lower bounds even in positive-width
/// isolators. The image 0 + 0 is selected ahead of the foreign sum 3.
#[test]
fn witnessed_lower_endpoints_survive_addition() {
    let mut zero = root(&[0, -3, 1], int(-1), int(2));
    zero.interval.lower = int(0);
    zero.interval.exact_root = Some(int(0));
    assert_selects(&zero, &int(0));
    check_image(&zero, &zero, Add, int(0));
}

/// A lower endpoint that is only a conjugate stays excluded.
#[test]
fn increasing_map_keeps_a_foreign_lower_root_out() {
    let one = root(&[0, -1, 1], int(0), int(1));
    check_image(&one, &exact(&int(0)), Add, int(1));
}

/// The owned minimum needs no bisection. A failed attempt cannot prevent
/// retry or change the selected pole, even with a common numerator factor.
#[test]
fn reciprocal_retry_preserves_selection_in_subsequent_images() {
    let mut one = point_isolator(&[-1, 1], int(1));
    one.constraint_index = 7;
    one.symbol = SymbolId(11);
    one.interval_index = 3;
    let two = root(&[2, -3, 1], int(1), int(2));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let transform = || transform_algebraic_roots_binary(&one, &two, Divide, policy);
        let denied = || {
            let report = transform();
            assert_eq!(
                report.status,
                AlgebraicRootBinaryTransformStatus::BudgetExhausted
            );
            assert!(report.representation.is_none());
        };
        let exhausted = with_budget(WorkBudget::ZERO, denied);
        assert_eq!(
            exhausted.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        let token = CancellationToken::new();
        token.cancel();
        let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, denied);
        assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
        let retry = with_budget(
            WorkBudget {
                refinements: 0,
                promotions: 1,
            },
            transform,
        );
        assert_eq!(retry.usage.promotions, 1);
        assert_eq!(retry.usage.refinements, 0);
        let report = retry.result.unwrap();
        assert_eq!(
            report.status,
            AlgebraicRootBinaryTransformStatus::Transformed
        );
        let image = report.representation.unwrap();
        assert_selects(&image, &q(1, 2));
        assert_eq!(image.constraint_index, one.constraint_index);
        assert_eq!(image.symbol, one.symbol);
        assert_eq!(image.interval_index, one.interval_index);
        let pole = [int(-1), int(2)];
        for numerator in [&[int(1)][..], &pole[..]] {
            let rejected =
                transform_algebraic_root_rational_image(&image, numerator, &pole, policy);
            assert_eq!(
                rejected.status,
                AlgebraicRootRationalImageStatus::CertifiedZeroDenominator
            );
            assert!(rejected.representation.is_none());
        }
        let mapped =
            transform_algebraic_root_rational_image(&image, &[int(1)], &[int(-1), int(1)], policy);
        assert_eq!(mapped.status, AlgebraicRootRationalImageStatus::Transformed);
        assert_selects(&mapped.representation.unwrap(), &int(-2));
        let zero =
            transform_algebraic_root_polynomial_image(&image, &[int(-1), int(0), int(4)], policy);
        assert_eq!(zero.status, AlgebraicRootPolynomialImageStatus::Transformed);
        assert_selects(&zero.representation.unwrap(), &int(0));
    }
}

/// Put roots at both ends so the half-open interval selects only the upper one.
fn partition(a: i64) -> AlgebraicRootRepresentation {
    root(&[a * (a - 1), 1 - 2 * a, 1], int(a - 1), int(a))
}

/// In (a−1,a] and (b−1,b], both upper endpoints are selected. Two
/// nonpositive operands attain the product minimum there, including
/// 0 × 0 where multiplying the two excluded roots would yield 1.
/// A nonnegative numerator and negative divisor attain the quotient
/// minimum at the same corner.
#[test]
fn signed_partitions_attain_the_product_and_quotient_minima() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let check = |a, b, op, expected| {
            let report = transform_algebraic_roots_binary(&partition(a), &partition(b), op, policy);
            assert_eq!(
                report.status,
                AlgebraicRootBinaryTransformStatus::Transformed,
                "{a} {op:?} {b}"
            );
            let image = report.representation.unwrap();
            assert_selects(&image, &expected);
            assert_eq!(image.exact_point_witness(), Some(&expected));
        };
        for a in 0..=3 {
            for b in 0..=3 {
                check(-a, -b, Multiply, int(a * b));
                if b > 0 {
                    check(a, -b, Divide, q(-a, b as u64));
                }
            }
        }
    }
}

/// The upper corner (−1, −1) yields the minimum 1 but the first operand
/// selects −2 strictly inside its interval. Only the excluded conjugate
/// −1/2 of the second operand could make the actual product equal to 1.
#[test]
fn competing_minimum_requires_source_incidence() {
    let left = root(&[2, 1], int(-3), int(-1));
    let right = point_isolator(&[1, 3, 2], int(-1));
    check_image(&left, &right, Multiply, int(2));
}

/// Each partition (a−1,a] selects a even though its excluded endpoint
/// produces further resultant roots. Division must separate
/// the excluded zero endpoint from a selected zero divisor.
#[test]
fn signed_partitions_separate_every_admitted_image() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for a in -3..=3 {
            for b in -3..=3 {
                let (left, right) = (partition(a), partition(b));
                for operation in [Add, Subtract, Multiply, Divide] {
                    let report = transform_algebraic_roots_binary(&left, &right, operation, policy);
                    if operation == Divide && b == 0 {
                        assert_eq!(
                            report.status,
                            AlgebraicRootBinaryTransformStatus::DenominatorMayContainZero
                        );
                        assert!(report.representation.is_none());
                        continue;
                    }
                    let expected = match operation {
                        Add => int(a + b),
                        Subtract => int(a - b),
                        Multiply => int(a * b),
                        Divide => q(a * b.signum(), b.unsigned_abs()),
                        _ => unreachable!(),
                    };
                    assert_eq!(
                        report.status,
                        AlgebraicRootBinaryTransformStatus::Transformed,
                        "{a} {operation:?} {b}"
                    );
                    let image = report.representation.unwrap();
                    assert_selects(&image, &expected);
                    assert_eq!(image.exact_point_witness(), Some(&expected));
                }
            }
        }
    }
}

/// Both signs of √3−√2 lie in the raw difference box. Squaring the
/// selected negative difference must isolate 5−2√6, not its conjugate.
#[test]
fn broad_difference_feeds_another_image() {
    use represented_roots::{assert_selects_root_of, sqrt};
    let mut left = root(&[-2, 0, 1], int(1), int(8));
    left.symbol = SymbolId(42);
    left.constraint_index = 17;
    left.interval_index = 9;
    let right = root(&[-3, 0, 1], int(1), int(8));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let arithmetic =
            arithmetic_algebraic_root_representations(&left, Some(&right), Subtract, policy);
        assert_eq!(
            arithmetic.status,
            AlgebraicRootArithmeticStatus::ComputedRepresentation
        );
        let image = arithmetic.result_representation.unwrap();
        assert_eq!(
            (image.symbol, image.constraint_index, image.interval_index),
            (SymbolId(42), 17, 9)
        );
        assert_selects_root_of(&image, &(sqrt(2) - sqrt(3)), &[1, 0, -10, 0, 1]);
        let square =
            transform_algebraic_root_polynomial_image(&image, &[int(0), int(0), int(1)], policy);
        assert_eq!(
            square.status,
            AlgebraicRootPolynomialImageStatus::Transformed
        );
        assert_selects_root_of(
            &square.representation.unwrap(),
            &(int(5) - int(2) * sqrt(6)),
            &[1, -10, 1],
        );
    }
}

/// A pole inside the original box must be excluded before elimination.
/// With no refinement units there is no promotion and no quotient.
#[test]
fn quotient_separates_a_foreign_pole_before_promotion() {
    let numerator = represented_roots::sqrt2();
    let divisor = root(&[-3, 0, 1], int(-1), int(3));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || transform_algebraic_roots_binary(&numerator, &divisor, Divide, policy);
        let attempt = with_budget(WorkBudget::ZERO, || {
            let report = run();
            assert_eq!(
                report.status,
                AlgebraicRootBinaryTransformStatus::BudgetExhausted
            );
            assert!(report.representation.is_none());
        });
        assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(attempt.usage.promotions, 0);
        let retry = run();
        assert_eq!(
            retry.status,
            AlgebraicRootBinaryTransformStatus::Transformed
        );
        represented_roots::assert_selects_root_of(
            &retry.representation.unwrap(),
            &q(2, 3).sqrt().unwrap(),
            &[-2, 0, 3],
        );
    }
}

/// Check denial at either source and both image bisections. The
/// resultant must survive multiple rounds without a second promotion.
#[test]
fn separation_charges_each_bisection_and_retries() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (power, steps) in [(3, 18), (20, 50), (90, 258)] {
            let upper = int(2).powi_i64(power).unwrap();
            let left = root(&[-2, 0, 1], int(1), upper.clone());
            let right = root(&[-3, 0, 1], int(1), upper);
            let run = || transform_algebraic_roots_binary(&left, &right, Subtract, policy);
            let denied = || {
                let report = run();
                assert_eq!(
                    report.status,
                    AlgebraicRootBinaryTransformStatus::BudgetExhausted
                );
                assert!(report.representation.is_none());
            };
            let mut limits = vec![0, 8, steps - 2, steps - 1];
            if power == 90 {
                // The old 64 steps per operand left both signs in the box.
                // Deny the first additional step, then either side of the next batch.
                limits.extend([126, 127, 128, 191, 192]);
            }
            for refinements in limits {
                let attempt = with_budget(
                    WorkBudget {
                        promotions: 1,
                        refinements,
                    },
                    denied,
                );
                assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::RootRefinement);
                assert_eq!(attempt.usage.refinements, refinements);
                assert_eq!(attempt.usage.promotions, 1);
            }
            let token = CancellationToken::new();
            token.cancel();
            let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, denied);
            assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
            let retry = with_budget(
                WorkBudget {
                    promotions: 1,
                    refinements: steps,
                },
                run,
            );
            assert_eq!(retry.usage.promotions, 1);
            assert_eq!(retry.usage.refinements, steps);
            let report = retry.result.unwrap();

            assert_eq!(
                report.status,
                AlgebraicRootBinaryTransformStatus::Transformed
            );
            represented_roots::assert_selects_root_of(
                &report.representation.unwrap(),
                &(represented_roots::sqrt(2) - represented_roots::sqrt(3)),
                &[1, 0, -10, 0, 1],
            );
        }
    }
}

/// Zero comparison rounds leave both (1, 2] intervals untouched. The
/// difference starts in [−1, 1], which contains both small roots of
/// (z² − 5)² − 24. Selecting √2 − √3 still charges the binary transform
/// for refining the operands and then the isolated image.
#[test]
fn zero_comparison_rounds_still_charge_difference_separation() {
    use hypersolve::{
        AlgebraicRootComparisonStatus, AlgebraicRootRefinementComparisonConfig,
        compare_algebraic_root_representations_by_difference,
    };
    use represented_roots::{assert_selects_root_of, sqrt};

    let left = root(&[-2, 0, 1], int(1), int(2));
    let mut right = root(&[-3, 0, 1], int(1), int(2));
    right.constraint_index = 1;
    let expected = sqrt(2) - sqrt(3);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let compare = || {
            let report = compare_algebraic_root_representations_by_difference(
                &left,
                &right,
                AlgebraicRootRefinementComparisonConfig {
                    policy,
                    max_refinement_rounds: 0,
                    steps_per_round: 1,
                },
            );
            assert_eq!(report.refinement.refinement_rounds, 0);
            assert!(report.refinement.left_refinements.is_empty());
            assert!(report.refinement.right_refinements.is_empty());
            assert_eq!(report.refinement.refined_left.as_ref(), &left);
            assert_eq!(report.refinement.refined_right.as_ref(), &right);
            assert_eq!(
                report.refinement.comparison.status,
                AlgebraicRootComparisonStatus::OverlappingIntervals
            );
            assert_eq!(report.refinement.comparison.ordering, None);
            report
        };
        for refinements in [0, 17] {
            let stop = with_budget(
                WorkBudget {
                    promotions: 1,
                    refinements,
                },
                || {
                    let report = compare();
                    assert_eq!(
                        report.comparison.status,
                        AlgebraicRootComparisonStatus::BudgetExhausted
                    );
                    assert_eq!(report.comparison.ordering, None);
                    let difference = report.difference.unwrap();
                    assert_eq!(
                        difference.status,
                        AlgebraicRootArithmeticStatus::BudgetExhausted
                    );
                    assert!(difference.exact_result.is_none());
                    assert!(difference.result_representation.is_none());
                },
            );
            assert_eq!(stop.result.unwrap_err().kind(), WorkKind::RootRefinement);
            assert_eq!(stop.usage.promotions, 1);
            assert_eq!(stop.usage.refinements, refinements);
        }
        // Eight bisections on each input and two on the difference.
        let retry = with_budget(
            WorkBudget {
                promotions: 1,
                refinements: 18,
            },
            compare,
        );
        let report = retry.result.unwrap();
        assert_eq!(retry.usage.promotions, 1);
        assert_eq!(retry.usage.refinements, 18);
        assert_eq!(
            report.comparison.status,
            AlgebraicRootComparisonStatus::Compared
        );
        assert_eq!(report.comparison.ordering, Some(std::cmp::Ordering::Less));
        let difference = report.difference.unwrap();
        assert_eq!(difference.operation, Subtract);
        assert_eq!(
            difference.status,
            AlgebraicRootArithmeticStatus::ComputedRepresentation
        );
        assert!(difference.exact_result.is_none());
        assert_selects_root_of(
            &difference.result_representation.unwrap(),
            &expected,
            &[1, 0, -10, 0, 1],
        );
    }
}

/// Positive roots differ by δ/(√(2+δ)+√2). Their difference and its
/// negative are both roots of (z²−4−δ)²−8(2+δ) in the first box.
#[test]
fn close_difference_separates_both_signs() {
    use represented_roots::{assert_selects_root_of_rationals, rational, sqrt, unchecked_root};
    let delta = int(2).powi_i64(-180).unwrap();
    let b = int(2) + &delta;
    let left = represented_roots::sqrt2();
    let right = unchecked_root(vec![-b.clone(), int(0), int(1)], int(1), int(2));
    let factor = [
        &delta * &delta,
        int(0),
        -int(2) * (int(4) + &delta),
        int(0),
        int(1),
    ]
    .map(|x| rational(&x));
    let gap = (&delta / (sqrt(2) + b.sqrt().unwrap())).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (l, r, expected, order) in [
            (&left, &right, -gap.clone(), std::cmp::Ordering::Less),
            (&right, &left, gap.clone(), std::cmp::Ordering::Greater),
        ] {
            let run = || transform_algebraic_roots_binary(l, r, Subtract, policy);
            let result = with_budget(
                WorkBudget {
                    promotions: 1,
                    refinements: 514,
                },
                run,
            );
            let report = result.result.unwrap();
            assert_eq!(
                report.status,
                AlgebraicRootBinaryTransformStatus::Transformed
            );
            assert_eq!(result.usage.promotions, 1);
            assert_eq!(result.usage.refinements, 514);
            assert_selects_root_of_rationals(&report.representation.unwrap(), &expected, &factor);
            use hypersolve::{
                AlgebraicRootComparisonStatus, AlgebraicRootRefinementComparisonConfig,
                compare_algebraic_root_representations_by_difference as compare,
            };
            let comparison = compare(
                l,
                r,
                AlgebraicRootRefinementComparisonConfig {
                    policy,
                    max_refinement_rounds: 0,
                    steps_per_round: 0,
                },
            );
            assert_eq!(
                comparison.comparison.status,
                AlgebraicRootComparisonStatus::Compared
            );
            assert_eq!(comparison.comparison.ordering, Some(order));
            assert_eq!(comparison.refinement.refinement_rounds, 0);
            assert!(comparison.difference.is_some());
            let arithmetic =
                arithmetic_algebraic_root_representations(l, Some(r), Subtract, policy);
            assert_eq!(
                arithmetic.status,
                AlgebraicRootArithmeticStatus::ComputedRepresentation
            );
            assert_selects_root_of_rationals(
                &arithmetic.result_representation.unwrap(),
                &expected,
                &factor,
            );
        }
    }
}

/// With lower bound zero and a second root at √2, the excluded
/// endpoint persists for over 64 steps. Both reciprocal maps need
/// the pole removed before they can evaluate the endpoints.
#[test]
fn distant_pole_is_excluded_before_division() {
    use hypersolve::{AlgebraicRootMobiusTransformStatus, transform_algebraic_root_mobius};
    let right = root(&[0, -2, 0, 1], int(0), int(2).powi_i64(100).unwrap());
    let left = exact(&int(1));
    let expected = represented_roots::sqrt(2) * q(1, 2);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let stop = with_budget(
            WorkBudget {
                promotions: 0,
                refinements: 64,
            },
            || {
                let report = transform_algebraic_roots_binary(&left, &right, Divide, policy);
                assert_eq!(
                    report.status,
                    AlgebraicRootBinaryTransformStatus::BudgetExhausted
                );
                assert!(report.representation.is_none());
            },
        );
        assert_eq!(stop.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(stop.usage.refinements, 64);
        assert_eq!(stop.usage.promotions, 0);
        let quotient = transform_algebraic_roots_binary(&left, &right, Divide, policy);
        assert_eq!(
            quotient.status,
            AlgebraicRootBinaryTransformStatus::Transformed
        );
        let reciprocal =
            transform_algebraic_root_mobius(&right, int(0), int(1), int(1), int(0), policy);
        assert_eq!(
            reciprocal.status,
            AlgebraicRootMobiusTransformStatus::Transformed
        );
        for image in [
            quotient.representation.unwrap(),
            reciprocal.representation.unwrap(),
        ] {
            represented_roots::assert_selects_root_of(&image, &expected, &[-1, 0, 2]);
        }
    }
}

/// The excluded zero of x(x²−2) would become an included endpoint
/// under reflection. Narrow the original selection before reversal.
#[test]
fn distant_boundary_survives_reflection() {
    use hypersolve::{AlgebraicRootAffineTransformStatus, transform_algebraic_root_affine};
    let source = root(&[0, -2, 0, 1], int(0), int(2).powi_i64(100).unwrap());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let negated = arithmetic_algebraic_root_representations(
            &source,
            None,
            AlgebraicRootArithmeticOp::Negate,
            policy,
        );
        assert_eq!(
            negated.status,
            AlgebraicRootArithmeticStatus::ComputedRepresentation
        );
        represented_roots::assert_selects_root_of(
            &negated.result_representation.unwrap(),
            &-represented_roots::sqrt(2),
            &[-2, 0, 1],
        );
        let reflected = transform_algebraic_root_affine(&source, int(-1), int(0), policy);
        assert_eq!(
            reflected.status,
            AlgebraicRootAffineTransformStatus::Transformed
        );
        let negative = reflected.representation.unwrap();
        represented_roots::assert_selects_root_of(
            &negative,
            &-represented_roots::sqrt(2),
            &[-2, 0, 1],
        );
        let back = transform_algebraic_root_affine(&negative, int(-1), int(0), policy);
        assert_eq!(back.status, AlgebraicRootAffineTransformStatus::Transformed);
        represented_roots::assert_selects_root_of(
            &back.representation.unwrap(),
            &represented_roots::sqrt(2),
            &[-2, 0, 1],
        );
    }
}

/// Zero divides (−1,1/2] at a non-dyadic fraction of the width.
/// Waiting for a midpoint equal to the pole can never terminate.
#[test]
fn selected_zero_requires_no_bisections() {
    let divisor = root(&[0, -2, 1], int(-1), q(1, 2));
    let left = represented_roots::sqrt2();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let denied = with_budget(WorkBudget::ZERO, || {
            transform_algebraic_roots_binary(&left, &divisor, Divide, policy)
        });
        let arithmetic = with_budget(WorkBudget::ZERO, || {
            arithmetic_algebraic_root_representations(&left, Some(&divisor), Divide, policy)
        });
        assert_eq!(
            arithmetic.result.unwrap().status,
            AlgebraicRootArithmeticStatus::CertifiedZeroDenominator
        );
        let report = denied.result.unwrap();
        assert_eq!(
            report.status,
            AlgebraicRootBinaryTransformStatus::DenominatorMayContainZero
        );
        assert!(report.representation.is_none());
    }
}
