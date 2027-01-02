//! Selection, comparison, arithmetic and image tests for represented univariate roots.
//!
//! Point fixtures supply their own witnesses. The generated interval substitutions
//! also exercise arbitrary coefficients and declared counts. They test transport
//! of the input data. The signed radical cases independently verify the selected
//! result by evaluating equations and inequalities in its field.

use hyperreal::Rational;
use num::bigint::{BigInt, BigUint};
use proptest::prelude::*;

use super::*;
use crate::model::Constraint;

/// Lift a signed fixture integer into the exact scalar domain.
fn real(value: i64) -> Real {
    Real::from(value)
}

/// Construct an exact rational fixture. The denominator must be nonzero.
fn ratio(numerator: i64, denominator: i64) -> Real {
    (real(numerator) / real(denominator)).unwrap()
}

/// Give a point its linear defining equation and a singleton isolator on symbol zero,
/// retaining the supplied constraint index.
fn exact_point_representation(constraint_index: usize, value: Real) -> AlgebraicRootRepresentation {
    AlgebraicRootRepresentation {
        constraint_index,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![-value.clone(), Real::one()],
        interval: IsolatedRootInterval {
            lower: value.clone(),
            upper: value.clone(),
            exact_root: Some(value),
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    }
}

/// Build 2 to the power −exponent using an arbitrary-width denominator for precision-
/// boundary witnesses.
fn dyadic(exponent: usize) -> Real {
    Real::new(
        Rational::from_bigint_fraction(BigInt::from(1_u8), BigUint::from(1_u8) << exponent)
            .unwrap(),
    )
}

/// A positive subterminal separation can reverse bounds, put a witness
/// outside its interval, or leave a nonzero polynomial residual at zero.
/// A warm approximate decision must never validate any of these payloads.
#[test]
fn root_validation_replays_bounds_and_witness_without_terminal_rounding() {
    use AlgebraicRootValidationStatus as Status;
    let tiny = crate::test_support::positive_below_terminal_precision();
    let _warm = compare_reals(&tiny, &Real::zero(), PredicatePolicy::APPROXIMATE_512);
    let mut reversed = exact_point_representation(0, Real::zero());
    reversed.interval.lower = tiny.clone();
    reversed.interval.exact_root = None;
    let mut outside = exact_point_representation(1, tiny.clone());
    outside.interval.lower = real(-1);
    outside.interval.upper = real(0);
    let mut nonroot = exact_point_representation(2, real(0));
    nonroot.polynomial_coefficients[0] = tiny.clone();
    // ε is genuinely inside [0, 1]. Lack of an endpoint comparison cannot
    // prove that this valid exact witness is outside the interval.
    let mut inside = exact_point_representation(3, tiny);
    inside.interval.lower = real(0);
    inside.interval.upper = real(1);
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        for (root, known) in [
            (&reversed, Status::InvalidInterval),
            (&outside, Status::WitnessOutsideInterval),
            (&nonroot, Status::WitnessDoesNotSatisfyPolynomial),
            (&inside, Status::Valid),
        ] {
            let report = validate_algebraic_root_representation(root, policy);
            assert!(
                report.status == known || report.status == Status::Undecided,
                "expected {known:?} or undecided, got {report:?}"
            );
        }
    }
}

/// Compare the exact points ε and zero after warming a terminal decision.
/// All three ordering APIs must either certify the true sign or leave it open.
#[test]
fn represented_point_order_preserves_subterminal_separation() {
    let tiny = crate::test_support::positive_below_terminal_precision();
    let _warm = compare_reals(&tiny, &Real::zero(), PredicatePolicy::APPROXIMATE_512);
    let point = exact_point_representation(0, tiny);
    let zero = exact_point_representation(1, Real::zero());
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        let config = AlgebraicRootRefinementComparisonConfig {
            policy,
            ..Default::default()
        };
        for (left, right, order) in [
            (&point, &zero, Ordering::Greater),
            (&zero, &point, Ordering::Less),
        ] {
            let reports = [
                compare_algebraic_root_representations(left, right, policy),
                compare_algebraic_root_representations_with_refinement(left, right, config.clone())
                    .comparison,
                compare_algebraic_root_representations_by_difference(left, right, config.clone())
                    .comparison,
            ];
            assert!(
                reports.iter().all(|report| matches!(
                    (&report.status, report.ordering),
                    (AlgebraicRootComparisonStatus::Undecided, None)
                ) || (report.status
                    == AlgebraicRootComparisonStatus::Compared
                    && report.ordering == Some(order))),
                "{reports:?}"
            );
        }
    }
}

/// Isolating x²−2 must retain both selected intervals and their defining coefficients
/// without inventing point witnesses.
#[test]
fn represented_roots_preserve_polynomial_and_interval_evidence() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_constraint(Constraint::equality(
        "sqrt two roots",
        x.clone().powi(2) - Expr::int(2),
    ));
    let reports =
        represent_univariate_algebraic_roots(&problem.analyze(), RootIsolationConfig::default());

    assert_eq!(reports.len(), 1);
    assert_eq!(
        reports[0].status,
        AlgebraicRootRepresentationStatus::Represented
    );
    assert_eq!(reports[0].roots.len(), 2);
    assert!(
        reports[0]
            .roots
            .iter()
            .all(AlgebraicRootRepresentation::is_valid)
    );
    assert!(
        reports[0]
            .roots
            .iter()
            .all(|root| root.exact_point_witness().is_none())
    );
    assert_eq!(
        reports[0].roots[0].polynomial_coefficients,
        vec![real(-2), Real::zero(), Real::one()]
    );
}

/// Isolate the roots of x²−1 with a unit width limit and replay each returned selection
/// against its equation.
#[test]
fn exact_rational_witnesses_replay_against_polynomial() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_constraint(Constraint::equality(
        "two rational roots",
        x.clone().powi(2) - Expr::int(1),
    ));
    let reports = represent_univariate_algebraic_roots(
        &problem.analyze(),
        RootIsolationConfig {
            max_interval_width: Some(Real::one()),
            max_refinement_steps: 8,
            ..RootIsolationConfig::default()
        },
    );

    assert_eq!(
        reports[0].status,
        AlgebraicRootRepresentationStatus::Represented
    );
    assert!(
        reports[0]
            .roots
            .iter()
            .any(|root| root.exact_point_witness() == Some(&real(1)))
    );
    assert!(reports[0].roots.iter().all(|root| {
        validate_algebraic_root_representation(root, PredicatePolicy::APPROXIMATE_512).status
            == AlgebraicRootValidationStatus::Valid
    }));
}

/// The count of two for x²−1 on (−2,2] is accurate but cannot select one root.
/// The interval [0,2] contains just one root, yet its proposed witness 2 fails.
#[test]
fn local_validation_distinguishes_nonunit_count_from_false_witness() {
    let two_roots = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-1), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(-2),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 2,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    assert_eq!(
        validate_algebraic_root_representation(&two_roots, PredicatePolicy::APPROXIMATE_512).status,
        AlgebraicRootValidationStatus::NonUnitIsolation
    );

    let bad_witness = AlgebraicRootRepresentation {
        interval: IsolatedRootInterval {
            lower: real(0),
            upper: real(2),
            exact_root: Some(real(2)),
            distinct_root_count: 1,
        },
        ..two_roots
    };
    assert_eq!(
        validate_algebraic_root_representation(&bad_witness, PredicatePolicy::APPROXIMATE_512)
            .status,
        AlgebraicRootValidationStatus::WitnessDoesNotSatisfyPolynomial
    );
}

/// For x²(x−1)², the partition (0,1] owns one distinct root despite its
/// multiplicity. A point witness selects either endpoint directly, while
/// a recount of its closed bounds must detect both roots.
#[test]
fn witness_replay_and_interval_recount_have_different_obligations() {
    let mut root = selected_interval_root(
        vec![real(0), real(0), real(1), real(-2), real(1)],
        real(0),
        real(1),
    );
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for witness in [None, Some(real(0)), Some(real(1)), None] {
            root.interval.exact_root = witness.clone();
            assert!(root.has_valid_local_evidence());
            let sign = if witness == Some(real(0)) {
                Ordering::Equal
            } else {
                Ordering::Greater
            };
            assert_eq!(represented_root_sign(&root, policy), Some(sign));
            let check = refine_isolated_univariate_polynomial_interval(
                &root.polynomial_coefficients,
                &root.interval,
                RootIsolationConfig {
                    policy,
                    max_interval_width: None,
                    max_refinement_steps: 0,
                },
            );
            assert_eq!(check.original_interval, root.interval);
            assert_eq!(check.refinement_steps, 0);
            if witness.is_some() {
                assert_eq!(check.status, IsolatedRootRefinementStatus::NonUnitIsolation);
                assert!(check.refined_interval.is_none());
            } else {
                assert_eq!(check.status, IsolatedRootRefinementStatus::ExactRoot);
                assert_eq!(check.refined_interval.unwrap().exact_root, Some(real(1)));
            }
        }
    }
}

/// The exact radical coefficient in x−√2 admits a selected root over the Real coefficient
/// domain.
#[test]
fn represented_roots_accept_exact_real_coefficient_fields() {
    let sqrt_two = real(2).sqrt().expect("positive exact square root");
    let root = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![-sqrt_two, Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    assert_eq!(
        validate_algebraic_root_representation(&root, PredicatePolicy::STRICT).status,
        AlgebraicRootValidationStatus::Valid
    );
}

/// Disjoint isolators order the two conjugates of √2. Reusing a selection gives equality.
#[test]
fn algebraic_root_comparison_orders_disjoint_intervals_and_witnesses() {
    let left = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-2), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(-2),
            upper: real(-1),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let right = AlgebraicRootRepresentation {
        constraint_index: 0,
        interval_index: 1,
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        ..left.clone()
    };

    let comparison =
        compare_algebraic_root_representations(&left, &right, PredicatePolicy::APPROXIMATE_512);
    assert_eq!(comparison.status, AlgebraicRootComparisonStatus::Compared);
    assert_eq!(comparison.ordering, Some(Ordering::Less));

    let same =
        compare_algebraic_root_representations(&left, &left, PredicatePolicy::APPROXIMATE_512);
    assert_eq!(
        same.status,
        AlgebraicRootComparisonStatus::SameRepresentation
    );
    assert_eq!(same.ordering, Some(Ordering::Equal));
}

/// Overlapping bounds can leave the order open, while a rejected admission precludes
/// comparison.
#[test]
fn algebraic_root_comparison_reports_overlap_and_invalid_evidence() {
    let valid = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-2), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(0),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let mut overlapping = valid.clone();
    overlapping.constraint_index = 1;
    overlapping.interval_index = 1;
    overlapping.interval = IsolatedRootInterval {
        lower: real(1),
        upper: real(3),
        exact_root: None,
        distinct_root_count: 1,
    };

    let comparison = compare_algebraic_root_representations(
        &valid,
        &overlapping,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        comparison.status,
        AlgebraicRootComparisonStatus::OverlappingIntervals
    );
    assert_eq!(comparison.ordering, None);

    let mut invalid = valid.clone();
    invalid.validation = AlgebraicRootValidationReport::invalid(
        AlgebraicRootValidationStatus::InvalidPolynomial,
        "test invalid",
    );
    assert_eq!(
        compare_algebraic_root_representations(&invalid, &valid, PredicatePolicy::APPROXIMATE_512)
            .status,
        AlgebraicRootComparisonStatus::InvalidEvidence
    );
}

/// Nested singleton selections of a common equation certify equality without refinement.
/// Corrupting the inner selection must prevent reuse.
#[test]
fn algebraic_root_comparison_reuses_nested_singleton_evidence() {
    for constant in [real(-2), -real(2).sqrt().unwrap()] {
        let outer = AlgebraicRootRepresentation {
            constraint_index: 0,
            symbol: SymbolId(0),
            interval_index: 0,
            polynomial_coefficients: vec![constant, Real::zero(), Real::one()],
            interval: IsolatedRootInterval {
                lower: Real::zero(),
                upper: real(2),
                exact_root: None,
                distinct_root_count: 1,
            },
            validation: AlgebraicRootValidationReport::valid(),
        };
        for (lower, upper) in [
            (real(1), ratio(3, 2)),
            (Real::zero(), ratio(3, 2)),
            (real(1), real(2)),
            (Real::zero(), real(2)),
        ] {
            let inner = AlgebraicRootRepresentation {
                constraint_index: 7,
                symbol: SymbolId(3),
                interval_index: 2,
                interval: IsolatedRootInterval {
                    lower,
                    upper,
                    ..outer.interval.clone()
                },
                ..outer.clone()
            };
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                for (left, right) in [(&outer, &inner), (&inner, &outer)] {
                    let report = compare_algebraic_root_representations_with_refinement(
                        left,
                        right,
                        AlgebraicRootRefinementComparisonConfig {
                            policy,
                            max_refinement_rounds: 0,
                            steps_per_round: 1,
                        },
                    );
                    assert_eq!(
                        report.comparison.status,
                        AlgebraicRootComparisonStatus::Compared
                    );
                    assert_eq!(report.comparison.ordering, Some(Ordering::Equal));
                    assert_eq!(report.refinement_rounds, 0);
                }
            }
            let mut invalid = inner;
            invalid.interval.distinct_root_count = 2;
            assert_eq!(
                compare_algebraic_root_representations(&outer, &invalid, PredicatePolicy::STRICT)
                    .status,
                AlgebraicRootComparisonStatus::InvalidEvidence,
            );
        }
    }
}

/// Overlapping isolators of opposite roots of x²−1 require refinement before ordering
/// either operand pair.
#[test]
fn algebraic_root_comparison_keeps_overlapping_conjugates_distinct() {
    let negative = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-1), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(-2),
            upper: ratio(1, 2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let positive = AlgebraicRootRepresentation {
        interval: IsolatedRootInterval {
            lower: ratio(-1, 2),
            upper: real(2),
            ..negative.interval.clone()
        },
        ..negative.clone()
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (left, right, expected) in [
            (&negative, &positive, Ordering::Less),
            (&positive, &negative, Ordering::Greater),
        ] {
            let direct = compare_algebraic_root_representations(left, right, policy);
            assert_eq!(
                direct.status,
                AlgebraicRootComparisonStatus::OverlappingIntervals
            );
            assert_eq!(direct.ordering, None);
            let refined = compare_algebraic_root_representations_with_refinement(
                left,
                right,
                AlgebraicRootRefinementComparisonConfig {
                    policy,
                    ..Default::default()
                },
            );
            assert_eq!(refined.comparison.ordering, Some(expected));
        }
    }
}

/// A point solving the same equation can be the excluded lower endpoint. Only the owned
/// root proves equality.
#[test]
fn algebraic_root_comparison_respects_owned_interval_endpoints() {
    let positive = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-1), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(-1),
            upper: real(1),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (value, expected) in [(real(-1), Ordering::Less), (real(1), Ordering::Equal)] {
            // Exercise the common-root proof independently of direct
            // ordering: the excluded conjugate also satisfies P(x).
            assert_eq!(
                admitted_exact_point_is_represented_root(&value, &positive, policy),
                Some(expected == Ordering::Equal),
            );
            for cached in [false, true] {
                let point = AlgebraicRootRepresentation {
                    constraint_index: 1,
                    interval: IsolatedRootInterval {
                        lower: value.clone(),
                        upper: value.clone(),
                        exact_root: cached.then(|| value.clone()),
                        distinct_root_count: 1,
                    },
                    ..positive.clone()
                };
                let comparison = compare_algebraic_root_representations(&point, &positive, policy);
                assert_eq!(comparison.status, AlgebraicRootComparisonStatus::Compared);
                assert_eq!(comparison.ordering, Some(expected));
                assert_eq!(
                    compare_algebraic_root_representations(&positive, &point, policy).ordering,
                    Some(expected.reverse()),
                );
            }
        }
    }
}

/// Mutating a previously admitted point invalidates its comparisons, sign and inferred
/// affine relation.
#[test]
fn algebraic_root_comparison_and_sign_replay_cached_valid_payloads() {
    let mut stale = exact_point_representation(0, real(2));
    stale.interval.lower = real(3);
    stale.interval.upper = real(3);
    stale.interval.exact_root = Some(real(3));
    let valid = exact_point_representation(1, real(4));

    assert!(stale.is_valid());
    assert_eq!(
        validate_algebraic_root_representation(&stale, PredicatePolicy::STRICT).status,
        AlgebraicRootValidationStatus::WitnessDoesNotSatisfyPolynomial
    );
    assert_eq!(
        compare_algebraic_root_representations(&stale, &stale, PredicatePolicy::STRICT).status,
        AlgebraicRootComparisonStatus::InvalidEvidence
    );

    let refined = compare_algebraic_root_representations_with_refinement(
        &stale,
        &valid,
        AlgebraicRootRefinementComparisonConfig::default(),
    );
    assert_eq!(
        refined.comparison.status,
        AlgebraicRootComparisonStatus::InvalidEvidence
    );
    assert_eq!(refined.refinement_rounds, 0);
    assert!(refined.left_refinements.is_empty());
    assert!(refined.right_refinements.is_empty());

    let difference = compare_algebraic_root_representations_by_difference(
        &stale,
        &valid,
        AlgebraicRootRefinementComparisonConfig::default(),
    );
    assert_eq!(
        difference.comparison.status,
        AlgebraicRootComparisonStatus::InvalidEvidence
    );
    assert!(difference.difference.is_none());
    assert_eq!(represented_root_sign(&stale, PredicatePolicy::STRICT), None);
    assert_eq!(
        translated_algebraic_root_difference(&stale, &valid, PredicatePolicy::STRICT).unwrap(),
        None
    );
    assert_eq!(
        algebraic_root_affine_relation(&stale, &valid).unwrap(),
        None
    );
}

/// A witnessed point supplies tighter bounds than its outer interval and can decide the
/// order before refinement.
#[test]
fn algebraic_root_comparison_uses_exact_witness_as_effective_interval() {
    let mut exact_three = exact_point_representation(0, real(3));
    exact_three.interval.lower = Real::zero();
    exact_three.interval.upper = real(4);
    let sqrt_two = AlgebraicRootRepresentation {
        constraint_index: 1,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-2), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };

    let direct =
        compare_algebraic_root_representations(&exact_three, &sqrt_two, PredicatePolicy::STRICT);
    assert_eq!(direct.status, AlgebraicRootComparisonStatus::Compared);
    assert_eq!(direct.ordering, Some(Ordering::Greater));

    let refined = compare_algebraic_root_representations_with_refinement(
        &exact_three,
        &sqrt_two,
        AlgebraicRootRefinementComparisonConfig::default(),
    );
    assert_eq!(refined.comparison.ordering, Some(Ordering::Greater));
    assert_eq!(refined.refinement_rounds, 0);
    assert!(refined.left_refinements.is_empty());
    assert!(refined.right_refinements.is_empty());
}

/// Separate √2 from the selected √3 by refining only the right isolator in one round.
#[test]
fn algebraic_root_refinement_skips_exact_point_operand() {
    let sqrt_two_value = real(2).sqrt().expect("positive exact square root");
    let sqrt_two = exact_point_representation(0, sqrt_two_value);
    let sqrt_three = AlgebraicRootRepresentation {
        constraint_index: 1,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-3), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };

    assert_eq!(
        compare_algebraic_root_representations(&sqrt_two, &sqrt_three, PredicatePolicy::STRICT,)
            .status,
        AlgebraicRootComparisonStatus::OverlappingIntervals
    );

    let refined = compare_algebraic_root_representations_with_refinement(
        &sqrt_two,
        &sqrt_three,
        AlgebraicRootRefinementComparisonConfig {
            policy: PredicatePolicy::STRICT,
            max_refinement_rounds: 4,
            steps_per_round: 1,
        },
    );
    assert_eq!(
        refined.comparison.status,
        AlgebraicRootComparisonStatus::Compared
    );
    assert_eq!(refined.comparison.ordering, Some(Ordering::Less));
    assert_eq!(refined.refinement_rounds, 1);
    assert!(refined.left_refinements.is_empty());
    assert_eq!(refined.right_refinements.len(), 1);
}

/// Refine an equation with a radical coefficient alongside a rational quadratic and retain
/// both refinement reports.
#[test]
fn algebraic_root_refinement_supports_exact_real_coefficient_fields() {
    let sqrt_two = real(2).sqrt().expect("positive exact square root");
    let exact_real_coefficients = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![-sqrt_two, Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: ratio(3, 2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let rational_coefficients = AlgebraicRootRepresentation {
        constraint_index: 1,
        polynomial_coefficients: vec![real(-3), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: ratio(7, 5),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        ..exact_real_coefficients.clone()
    };

    let report = compare_algebraic_root_representations_with_refinement(
        &exact_real_coefficients,
        &rational_coefficients,
        AlgebraicRootRefinementComparisonConfig {
            policy: PredicatePolicy::STRICT,
            max_refinement_rounds: 2,
            steps_per_round: 1,
        },
    );

    assert_eq!(
        report.comparison.status,
        AlgebraicRootComparisonStatus::Compared
    );
    assert_eq!(report.comparison.ordering, Some(Ordering::Less));
    assert_eq!(report.refinement_rounds, 1);
    assert!(matches!(
        report.left_refinements[0].status,
        IsolatedRootRefinementStatus::Refined | IsolatedRootRefinementStatus::ExactRoot
    ));
    assert!(matches!(
        report.right_refinements[0].status,
        IsolatedRootRefinementStatus::Refined | IsolatedRootRefinementStatus::ExactRoot
    ));
    assert!(
        crate::test_support::real_order(
            &report.refined_left.interval.upper,
            &report.refined_right.interval.lower
        )
        .is_lt()
    );
}

/// Refining overlapping selections for √2 and √3 must establish their strict order.
#[test]
fn algebraic_root_refinement_comparison_orders_overlapping_intervals() {
    let sqrt_two = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-2), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: ratio(7, 5),
            upper: ratio(3, 2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let sqrt_three = AlgebraicRootRepresentation {
        constraint_index: 1,
        polynomial_coefficients: vec![real(-3), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        ..sqrt_two.clone()
    };

    assert_eq!(
        compare_algebraic_root_representations(
            &sqrt_two,
            &sqrt_three,
            PredicatePolicy::APPROXIMATE_512
        )
        .status,
        AlgebraicRootComparisonStatus::OverlappingIntervals
    );

    let refined = compare_algebraic_root_representations_with_refinement(
        &sqrt_two,
        &sqrt_three,
        AlgebraicRootRefinementComparisonConfig {
            max_refinement_rounds: 8,
            steps_per_round: 1,
            ..AlgebraicRootRefinementComparisonConfig::default()
        },
    );

    assert_eq!(
        refined.comparison.status,
        AlgebraicRootComparisonStatus::Compared
    );
    assert_eq!(refined.comparison.ordering, Some(Ordering::Less));
    assert!(!refined.left_refinements.is_empty());
    assert!(!refined.right_refinements.is_empty());
    assert!(
        crate::test_support::real_order(
            &refined.refined_left.interval.upper,
            &refined.refined_right.interval.lower
        )
        .is_lt()
    );
}

/// When the initial intervals overlap, a constructed difference can establish the order of
/// √2 and √3.
#[test]
fn algebraic_root_difference_comparison_orders_constructed_overlap() {
    let sqrt_two = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-2), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: ratio(7, 5),
            upper: ratio(3, 2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let sqrt_three = AlgebraicRootRepresentation {
        constraint_index: 1,
        symbol: SymbolId(1),
        polynomial_coefficients: vec![real(-3), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: ratio(29, 20),
            upper: ratio(9, 5),
            exact_root: None,
            distinct_root_count: 1,
        },
        ..sqrt_two.clone()
    };

    let report = compare_algebraic_root_representations_by_difference(
        &sqrt_two,
        &sqrt_three,
        AlgebraicRootRefinementComparisonConfig {
            max_refinement_rounds: 0,
            ..AlgebraicRootRefinementComparisonConfig::default()
        },
    );

    assert_eq!(
        report.refinement.comparison.status,
        AlgebraicRootComparisonStatus::OverlappingIntervals
    );
    assert_eq!(
        report.comparison.status,
        AlgebraicRootComparisonStatus::Compared
    );
    assert_eq!(report.comparison.ordering, Some(Ordering::Less));
    let difference = report.difference.as_ref().unwrap();
    assert_eq!(
        difference.status,
        AlgebraicRootArithmeticStatus::ComputedRepresentation
    );
    let difference_root = difference.result_representation.as_ref().unwrap();
    assert!(
        crate::test_support::real_order(&difference_root.interval.upper, &Real::zero()).is_lt()
    );
}

/// Direct order or representation identity completes difference comparison with zero
/// refinement rounds and no difference object.
#[test]
fn algebraic_root_difference_comparison_returns_direct_orders_without_construction() {
    let left = exact_point_representation(0, real(2));
    let right = exact_point_representation(1, real(3));

    let report = compare_algebraic_root_representations_by_difference(
        &left,
        &right,
        AlgebraicRootRefinementComparisonConfig {
            policy: PredicatePolicy::STRICT,
            max_refinement_rounds: 0,
            steps_per_round: 1,
        },
    );

    assert_eq!(
        report.comparison.status,
        AlgebraicRootComparisonStatus::Compared
    );
    assert_eq!(report.comparison.ordering, Some(Ordering::Less));
    assert_eq!(report.refinement.refinement_rounds, 0);
    assert!(report.refinement.left_refinements.is_empty());
    assert!(report.refinement.right_refinements.is_empty());
    assert!(report.difference.is_none());

    let same = compare_algebraic_root_representations_by_difference(
        &left,
        &left,
        AlgebraicRootRefinementComparisonConfig::default(),
    );
    assert_eq!(
        same.comparison.status,
        AlgebraicRootComparisonStatus::SameRepresentation
    );
    assert_eq!(same.comparison.ordering, Some(Ordering::Equal));
    assert_eq!(same.refinement.refinement_rounds, 0);
    assert!(same.difference.is_none());
}

/// Separate selections of the same irrational root can certify equality.
#[test]
fn algebraic_root_comparison_recognizes_equal_irrational_singletons() {
    let sqrt_two = real(2).sqrt().expect("positive exact square root");
    let cached = exact_point_representation(0, sqrt_two.clone());
    let uncached = AlgebraicRootRepresentation {
        constraint_index: 1,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-2), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: sqrt_two.clone(),
            upper: sqrt_two,
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };

    let comparison =
        compare_algebraic_root_representations(&uncached, &cached, PredicatePolicy::STRICT);
    assert_eq!(comparison.status, AlgebraicRootComparisonStatus::Compared);
    assert_eq!(comparison.ordering, Some(Ordering::Equal));
}

/// A point satisfying the equation within the owned isolator proves equality without
/// constructing a difference, for both rational and radical points.
#[test]
fn algebraic_root_difference_comparison_matches_exact_point_to_isolator() {
    let exact_two = exact_point_representation(0, real(2));
    let interval_two = AlgebraicRootRepresentation {
        constraint_index: 1,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(6), real(-5), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: ratio(5, 2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };

    let report = compare_algebraic_root_representations_by_difference(
        &exact_two,
        &interval_two,
        AlgebraicRootRefinementComparisonConfig {
            policy: PredicatePolicy::STRICT,
            max_refinement_rounds: 0,
            steps_per_round: 1,
        },
    );

    assert_eq!(
        report.comparison.status,
        AlgebraicRootComparisonStatus::Compared
    );
    assert_eq!(report.comparison.ordering, Some(Ordering::Equal));
    assert!(
        report
            .comparison
            .message
            .as_deref()
            .is_some_and(|message| message.contains("shared polynomial root"))
    );
    assert_eq!(report.refinement.refinement_rounds, 0);
    assert!(report.difference.is_none());

    let exact_sqrt_two =
        exact_point_representation(2, real(2).sqrt().expect("positive exact square root"));
    let sqrt_two_interval = AlgebraicRootRepresentation {
        constraint_index: 3,
        polynomial_coefficients: vec![real(-2), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        ..interval_two
    };
    let exact_real_report = compare_algebraic_root_representations_by_difference(
        &exact_sqrt_two,
        &sqrt_two_interval,
        AlgebraicRootRefinementComparisonConfig {
            policy: PredicatePolicy::STRICT,
            max_refinement_rounds: 0,
            steps_per_round: 1,
        },
    );
    assert_eq!(exact_real_report.comparison.ordering, Some(Ordering::Equal));
    assert!(exact_real_report.difference.is_none());
}

/// Two different equations selecting a common radical root can prove equality before
/// refinement or subtraction.
#[test]
fn algebraic_root_difference_comparison_certifies_shared_polynomial_root() {
    let sqrt_two = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-2), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: ratio(7, 5),
            upper: ratio(3, 2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let same_root_with_extra_factor = AlgebraicRootRepresentation {
        constraint_index: 1,
        symbol: SymbolId(1),
        polynomial_coefficients: vec![real(-6), real(-2), real(3), Real::one()],
        ..sqrt_two.clone()
    };

    let report = compare_algebraic_root_representations_by_difference(
        &sqrt_two,
        &same_root_with_extra_factor,
        AlgebraicRootRefinementComparisonConfig::default(),
    );

    assert_eq!(
        report.comparison.status,
        AlgebraicRootComparisonStatus::Compared
    );
    assert_eq!(report.comparison.ordering, Some(Ordering::Equal));
    assert_eq!(report.refinement.refinement_rounds, 0);
    assert!(report.difference.is_none());
}

/// Recover the signed rational difference between translated irrational selections even
/// when their separation is below 512 bits.
#[test]
fn algebraic_root_difference_certifies_exact_translation_beyond_512_bits() {
    let epsilon = dyadic(600);
    let half = ratio(1, 2);
    let left = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![-half.clone(), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: half.clone(),
            upper: Real::one(),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let right = AlgebraicRootRepresentation {
        constraint_index: 1,
        symbol: SymbolId(1),
        polynomial_coefficients: vec![
            &epsilon * &epsilon - half,
            -(&epsilon * Real::from(2_i8)),
            Real::one(),
        ],
        ..left.clone()
    };

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        assert_eq!(
            translated_algebraic_root_difference(&left, &right, policy).unwrap(),
            Some(-epsilon.clone())
        );
        assert_eq!(
            translated_algebraic_root_difference(&right, &left, policy).unwrap(),
            Some(epsilon.clone())
        );
        assert_eq!(
            algebraic_root_affine_relation(&left, &right).unwrap(),
            Some(AlgebraicRootAffineRelation {
                scale: Real::one(),
                offset: epsilon.clone(),
            })
        );
        let report = compare_algebraic_root_representations_by_difference(
            &left,
            &right,
            AlgebraicRootRefinementComparisonConfig {
                policy,
                max_refinement_rounds: 0,
                steps_per_round: 1,
            },
        );
        assert_eq!(
            report.comparison.status,
            AlgebraicRootComparisonStatus::Compared
        );
        assert_eq!(report.comparison.ordering, Some(Ordering::Less));
        let difference = report.difference.unwrap();
        assert_eq!(
            difference.status,
            AlgebraicRootArithmeticStatus::ComputedExactRationalWitness
        );
        assert_eq!(difference.exact_result, Some(-epsilon.clone()));
    }
}

/// Infer the scale 1/2 and offset 2⁻⁶⁰⁰ from the selected equations and recover the
/// inverse map in the other direction.
#[test]
fn algebraic_root_affine_relation_certifies_scale_and_offset_beyond_512_bits() {
    let epsilon = dyadic(600);
    let half = ratio(1, 2);
    let scale = ratio(1, 2);
    let left = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![-half.clone(), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: half,
            upper: Real::one(),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let right = AlgebraicRootRepresentation {
        constraint_index: 1,
        symbol: SymbolId(1),
        interval_index: 0,
        polynomial_coefficients: vec![
            &epsilon * &epsilon - ratio(1, 8),
            -(&epsilon * Real::from(2_i8)),
            Real::one(),
        ],
        interval: IsolatedRootInterval {
            lower: ratio(1, 4) + epsilon.clone(),
            upper: ratio(1, 2) + epsilon.clone(),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };

    assert_eq!(
        algebraic_root_affine_relation(&left, &right).unwrap(),
        Some(AlgebraicRootAffineRelation {
            scale: scale.clone(),
            offset: epsilon.clone(),
        })
    );
    assert_eq!(
        algebraic_root_affine_relation(&right, &left).unwrap(),
        Some(AlgebraicRootAffineRelation {
            scale: Real::from(2_i8),
            offset: -(Real::from(2_i8) * epsilon.clone()),
        })
    );
}

/// Install the supplied coefficients and unwitnessed interval with a claimed singleton
/// count, then require strict local validation.
fn selected_interval_root(
    coefficients: Vec<Real>,
    lower: Real,
    upper: Real,
) -> AlgebraicRootRepresentation {
    let mut root = exact_point_representation(0, Real::zero());
    root.polynomial_coefficients = coefficients;
    root.interval = IsolatedRootInterval {
        lower,
        upper,
        exact_root: None,
        distinct_root_count: 1,
    };
    root.validation = validate_algebraic_root_representation(&root, PredicatePolicy::STRICT);
    assert!(root.is_valid());
    root
}

/// Infer the signed scale and translation of selected images with exact real coefficients,
/// including a π offset.
#[test]
fn affine_relations_preserve_exact_real_coefficients_and_selected_orientation() {
    let root = selected_interval_root(
        vec![-Real::pi(), Real::zero(), Real::zero(), real(4)],
        real(0),
        real(1),
    );
    for scale in [ratio(1, 2), real(-2)] {
        let offset = Real::pi();
        let image = transform_algebraic_root_affine(
            &root,
            scale.clone(),
            offset.clone(),
            PredicatePolicy::STRICT,
        )
        .representation
        .unwrap();
        let relation = algebraic_root_affine_relation(&root, &image)
            .unwrap()
            .expect("exact cubic chart transport");
        assert_eq!(relation.scale, scale);
        assert_eq!(relation.offset, offset);
    }
    let root = selected_interval_root(vec![real(-2), real(0), real(1)], real(1), real(2));
    for sign in [-1, 1] {
        let scale = real(sign) * real(3).sqrt().unwrap();
        let image = transform_algebraic_root_affine(
            &root,
            scale.clone(),
            Real::pi(),
            PredicatePolicy::STRICT,
        )
        .representation
        .unwrap();
        let relation = algebraic_root_affine_relation(&root, &image)
            .unwrap()
            .expect("exact nonrational scale and offset");
        assert_eq!(relation.scale, scale);
        assert_eq!(relation.offset, Real::pi());
    }
}

/// Matching quartic coefficients alone cannot send the selected root 1/2 to 3/2 under
/// either candidate unit scale.
#[test]
fn affine_inference_replays_selection_instead_of_only_matching_coefficients() {
    // These positive roots share a polynomial, but neither inferred scale
    // (+/-1) sends the selected 1/2 root to the selected 3/2 root.
    let left = selected_interval_root(
        vec![real(9), real(0), real(-40), real(0), real(16)],
        real(0),
        real(1),
    );
    let right = selected_interval_root(left.polynomial_coefficients.clone(), real(1), real(2));
    assert!(
        algebraic_root_affine_relation(&left, &right)
            .unwrap()
            .is_none()
    );
}

/// A unit isolator touching zero and its constant coefficient can certify positive,
/// negative or zero roots.
#[test]
fn represented_root_sign_uses_exact_zero_endpoint_evidence() {
    let negative_sqrt_two = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-2), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(-2),
            upper: Real::zero(),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let positive_sqrt_two = AlgebraicRootRepresentation {
        interval: IsolatedRootInterval {
            lower: Real::zero(),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        ..negative_sqrt_two.clone()
    };
    let zero = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(-1),
            upper: real(1),
            exact_root: None,
            distinct_root_count: 1,
        },
        ..negative_sqrt_two.clone()
    };
    let crossing_nonzero = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![real(-1), real(1), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(-1),
            upper: real(1),
            exact_root: None,
            distinct_root_count: 1,
        },
        ..negative_sqrt_two.clone()
    };

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        assert_eq!(
            represented_root_sign(&negative_sqrt_two, policy),
            Some(Ordering::Less)
        );
        assert_eq!(
            represented_root_sign(&positive_sqrt_two, policy),
            Some(Ordering::Greater)
        );
        assert_eq!(represented_root_sign(&zero, policy), Some(Ordering::Equal));
        assert_eq!(represented_root_sign(&crossing_nonzero, policy), None);
    }
}

/// For x(x−1) on (0,2] the selected root is positive. For x(x+1) on (−1,0] it is zero.
#[test]
fn represented_root_sign_respects_zero_endpoint_ownership() {
    // x(x-1): the source owns 1 in (0, 2], despite vanishing at 0.
    let positive = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![Real::zero(), real(-1), Real::one()],
        interval: IsolatedRootInterval {
            lower: Real::zero(),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    // x(x+1): the source owns 0 in (-1, 0], excluding -1.
    let zero = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![Real::zero(), Real::one(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(-1),
            upper: Real::zero(),
            exact_root: None,
            distinct_root_count: 1,
        },
        ..positive.clone()
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        assert_eq!(
            represented_root_sign(&positive, policy),
            Some(Ordering::Greater)
        );
        assert_eq!(represented_root_sign(&zero, policy), Some(Ordering::Equal));
    }
}

/// Adding the rational point witnesses two and three must yield exact five under either
/// policy.
#[test]
fn algebraic_root_arithmetic_uses_the_explicit_policy() {
    let left = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-2), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(2),
            upper: real(2),
            exact_root: Some(real(2)),
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let right = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![real(-3), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(3),
            upper: real(3),
            exact_root: Some(real(3)),
            distinct_root_count: 1,
        },
        ..left.clone()
    };

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let report = arithmetic_algebraic_root_representations(
            &left,
            Some(&right),
            AlgebraicRootArithmeticOp::Add,
            policy,
        );
        assert_eq!(
            report.status,
            AlgebraicRootArithmeticStatus::ComputedExactRationalWitness
        );
        assert_eq!(report.exact_result, Some(real(5)));
    }
}

/// Check exact rational values of addition, multiplication, division and negation when the
/// policy permits a terminal approximation.
#[test]
fn rational_point_arithmetic_stays_exact_under_approximate_policy() {
    let left = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-2), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(2),
            upper: real(2),
            exact_root: Some(real(2)),
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let right = AlgebraicRootRepresentation {
        constraint_index: 1,
        polynomial_coefficients: vec![real(-3), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(3),
            upper: real(3),
            exact_root: Some(real(3)),
            distinct_root_count: 1,
        },
        ..left.clone()
    };

    let sum = arithmetic_algebraic_root_representations(
        &left,
        Some(&right),
        AlgebraicRootArithmeticOp::Add,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        sum.status,
        AlgebraicRootArithmeticStatus::ComputedExactRationalWitness
    );
    assert_eq!(sum.exact_result, Some(real(5)));

    let product = arithmetic_algebraic_root_representations(
        &left,
        Some(&right),
        AlgebraicRootArithmeticOp::Multiply,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(product.exact_result, Some(real(6)));

    let quotient = arithmetic_algebraic_root_representations(
        &right,
        Some(&left),
        AlgebraicRootArithmeticOp::Divide,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(quotient.exact_result, Some((real(3) / real(2)).unwrap()));

    let negation = arithmetic_algebraic_root_representations(
        &left,
        None,
        AlgebraicRootArithmeticOp::Negate,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(negation.exact_result, Some(real(-2)));
}

/// Replay mutated operands before direct arithmetic, while admitting a scaled linear
/// equation that still vanishes at its witness.
#[test]
fn algebraic_root_arithmetic_replays_cached_input_validation_strictly() {
    let mut stale = exact_point_representation(0, real(2));
    stale.polynomial_coefficients[0] = real(-3);
    assert!(stale.is_valid());

    let negation = arithmetic_algebraic_root_representations(
        &stale,
        None,
        AlgebraicRootArithmeticOp::Negate,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        negation.status,
        AlgebraicRootArithmeticStatus::InvalidEvidence
    );
    assert!(negation.exact_result.is_none());
    assert!(negation.result_representation.is_none());

    let valid = exact_point_representation(1, real(5));
    let sum = arithmetic_algebraic_root_representations(
        &valid,
        Some(&stale),
        AlgebraicRootArithmeticOp::Add,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(sum.status, AlgebraicRootArithmeticStatus::InvalidEvidence);

    let mut stale_interval = AlgebraicRootRepresentation {
        constraint_index: 2,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-2), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    stale_interval.interval.lower = real(3);
    let zero = exact_point_representation(3, Real::zero());
    let zero_product = arithmetic_algebraic_root_representations(
        &stale_interval,
        Some(&zero),
        AlgebraicRootArithmeticOp::Multiply,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        zero_product.status,
        AlgebraicRootArithmeticStatus::InvalidEvidence
    );
    let identity = arithmetic_algebraic_root_representations(
        &stale_interval,
        Some(&stale_interval),
        AlgebraicRootArithmeticOp::Subtract,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        identity.status,
        AlgebraicRootArithmeticStatus::InvalidEvidence
    );

    let mut noncanonical = exact_point_representation(4, real(2));
    noncanonical.polynomial_coefficients = vec![real(-4), real(2)];
    let accepted = arithmetic_algebraic_root_representations(
        &noncanonical,
        None,
        AlgebraicRootArithmeticOp::Negate,
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        accepted.status,
        AlgebraicRootArithmeticStatus::ComputedExactRationalWitness
    );
    assert_eq!(accepted.exact_result, Some(real(-2)));
}

/// A binary request missing the right selection fails before interval construction.
#[test]
fn algebraic_root_arithmetic_rejects_missing_binary_operand_before_routing() {
    let sqrt_two = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-2), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let report = arithmetic_algebraic_root_representations(
        &sqrt_two,
        None,
        AlgebraicRootArithmeticOp::Add,
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        report.status,
        AlgebraicRootArithmeticStatus::InvalidEvidence
    );
    assert!(report.message.as_deref().unwrap().contains("right input"));
}

/// Adding π to √2 and negating √2 produce exact scalar witnesses carrying the general Real
/// status.
#[test]
fn algebraic_root_arithmetic_returns_exact_nonrational_real_witnesses() {
    let sqrt_two_value = real(2).sqrt().unwrap();
    let pi_value = Real::pi();
    let sqrt_two = exact_point_representation(0, sqrt_two_value.clone());
    let pi = exact_point_representation(1, pi_value.clone());
    let expected = sqrt_two_value + pi_value;
    assert!(expected.exact_rational_ref().is_none());

    let sum = arithmetic_algebraic_root_representations(
        &sqrt_two,
        Some(&pi),
        AlgebraicRootArithmeticOp::Add,
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        sum.status,
        AlgebraicRootArithmeticStatus::ComputedExactRealWitness
    );
    assert_eq!(sum.exact_result, Some(expected));
    assert!(sum.result_representation.is_none());

    let negation = arithmetic_algebraic_root_representations(
        &sqrt_two,
        None,
        AlgebraicRootArithmeticOp::Negate,
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        negation.status,
        AlgebraicRootArithmeticStatus::ComputedExactRealWitness
    );
    assert_eq!(negation.exact_result, Some(-real(2).sqrt().unwrap()));
    assert!(negation.result_representation.is_none());
}

/// Multiplying the constructed reciprocal by its certified nonzero denominator must give
/// exactly one.
#[test]
fn algebraic_root_arithmetic_divides_by_policy_certified_exact_point() {
    let denominator_value = crate::test_support::exact_normal_positive();
    let numerator = exact_point_representation(0, Real::one());
    let denominator = exact_point_representation(1, denominator_value.clone());

    let quotient = arithmetic_algebraic_root_representations(
        &numerator,
        Some(&denominator),
        AlgebraicRootArithmeticOp::Divide,
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        quotient.status,
        AlgebraicRootArithmeticStatus::ComputedExactRealWitness
    );
    assert!(quotient.result_representation.is_none());
    let value = quotient.exact_result.as_ref().expect("exact Real quotient");
    assert_eq!(
        compare_reals(
            &(value.clone() * denominator_value),
            &Real::one(),
            PredicatePolicy::STRICT,
        )
        .value(),
        Some(Ordering::Equal)
    );
}

/// A zero dividend can produce exact zero when the selected divisor is proved nonzero,
/// including an isolator touching zero.
#[test]
fn algebraic_root_arithmetic_certifies_zero_dividend_and_touching_nonzero_divisor() {
    let sqrt_two = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-2), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let zero = exact_point_representation(1, Real::zero());
    let quotient = arithmetic_algebraic_root_representations(
        &zero,
        Some(&sqrt_two),
        AlgebraicRootArithmeticOp::Divide,
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        quotient.status,
        AlgebraicRootArithmeticStatus::ComputedExactRationalWitness
    );
    assert_eq!(quotient.exact_result, Some(Real::zero()));

    let touching_zero_one = AlgebraicRootRepresentation {
        constraint_index: 2,
        polynomial_coefficients: vec![real(-1), Real::one()],
        interval: IsolatedRootInterval {
            lower: Real::zero(),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        ..sqrt_two
    };
    let identity = arithmetic_algebraic_root_representations(
        &touching_zero_one,
        Some(&touching_zero_one),
        AlgebraicRootArithmeticOp::Divide,
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        identity.status,
        AlgebraicRootArithmeticStatus::ComputedExactRationalWitness
    );
    assert_eq!(identity.exact_result, Some(Real::one()));
}

/// Reduce the square of a selected quadratic root through its defining relation and
/// inspect the resulting representation.
#[test]
fn algebraic_root_arithmetic_reduces_same_quadratic_square_to_affine_relation() {
    let root = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-1), Real::one(), Real::one()],
        interval: IsolatedRootInterval {
            lower: Real::zero(),
            upper: Real::one(),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let square = arithmetic_algebraic_root_representations(
        &root,
        Some(&root),
        AlgebraicRootArithmeticOp::Multiply,
        PredicatePolicy::STRICT,
    );
    let expected =
        transform_algebraic_root_affine(&root, -Real::one(), Real::one(), PredicatePolicy::STRICT);

    assert_eq!(
        square.status,
        AlgebraicRootArithmeticStatus::ComputedRepresentation
    );
    assert_eq!(square.result_representation, expected.representation);
}

/// A point witness translates √2 by π. When both inputs are interval
/// selections with nonrational coefficients the binary route reports its limit.
#[test]
fn algebraic_root_arithmetic_supports_exact_real_scalars_and_reports_unsupported_fields() {
    let sqrt_two = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-2), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let pi_value = Real::pi();
    let pi = exact_point_representation(1, pi_value.clone());
    let arithmetic = arithmetic_algebraic_root_representations(
        &sqrt_two,
        Some(&pi),
        AlgebraicRootArithmeticOp::Add,
        PredicatePolicy::STRICT,
    );
    let affine =
        transform_algebraic_root_affine(&sqrt_two, Real::one(), pi_value, PredicatePolicy::STRICT);
    assert_eq!(
        arithmetic.status,
        AlgebraicRootArithmeticStatus::ComputedRepresentation
    );
    assert_eq!(arithmetic.result_representation, affine.representation);

    let sqrt_two_value = real(2).sqrt().unwrap();
    let exact_real_left = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![-sqrt_two_value, Real::one()],
        ..sqrt_two.clone()
    };
    let exact_real_right = AlgebraicRootRepresentation {
        constraint_index: 2,
        polynomial_coefficients: vec![-Real::pi(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(3),
            upper: real(4),
            exact_root: None,
            distinct_root_count: 1,
        },
        ..sqrt_two
    };
    let unsupported = arithmetic_algebraic_root_representations(
        &exact_real_left,
        Some(&exact_real_right),
        AlgebraicRootArithmeticOp::Add,
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        unsupported.status,
        AlgebraicRootArithmeticStatus::NonRationalInput
    );
}

/// Negation reflects an admitted interval and retains its polynomial evidence. A failed
/// saved admission blocks arithmetic.
#[test]
fn negation_reflects_interval_only_roots_and_rejects_failed_admission() {
    let interval_only = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-2), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let report = arithmetic_algebraic_root_representations(
        &interval_only,
        None,
        AlgebraicRootArithmeticOp::Negate,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        report.status,
        AlgebraicRootArithmeticStatus::ComputedRepresentation
    );
    let negated = report.result_representation.as_ref().unwrap();
    assert_eq!(
        negated.polynomial_coefficients,
        vec![real(-2), Real::zero(), Real::one()]
    );
    assert_eq!(negated.interval.lower, real(-2));
    assert_eq!(negated.interval.upper, real(-1));
    assert!(negated.exact_point_witness().is_none());

    let mut invalid = interval_only;
    invalid.validation = AlgebraicRootValidationReport::invalid(
        AlgebraicRootValidationStatus::InvalidPolynomial,
        "test invalid",
    );
    let invalid_report = arithmetic_algebraic_root_representations(
        &invalid,
        None,
        AlgebraicRootArithmeticOp::Negate,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        invalid_report.status,
        AlgebraicRootArithmeticStatus::InvalidEvidence
    );
}

/// Exercise scalar, same-root and independent-radical arithmetic, checking selected
/// bounds, equations and exact rational identities.
#[test]
fn interval_arithmetic_uses_scalar_maps_identities_and_independent_images() {
    let sqrt_two = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-2), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let rational_three = AlgebraicRootRepresentation {
        constraint_index: 1,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-3), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(3),
            upper: real(3),
            exact_root: Some(real(3)),
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let rational_two = AlgebraicRootRepresentation {
        constraint_index: 2,
        polynomial_coefficients: vec![real(-2), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(2),
            upper: real(2),
            exact_root: Some(real(2)),
            distinct_root_count: 1,
        },
        ..rational_three.clone()
    };
    let rational_zero = AlgebraicRootRepresentation {
        constraint_index: 3,
        polynomial_coefficients: vec![Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: Real::zero(),
            upper: Real::zero(),
            exact_root: Some(Real::zero()),
            distinct_root_count: 1,
        },
        ..rational_three.clone()
    };

    let sum = arithmetic_algebraic_root_representations(
        &sqrt_two,
        Some(&rational_three),
        AlgebraicRootArithmeticOp::Add,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        sum.status,
        AlgebraicRootArithmeticStatus::ComputedRepresentation
    );
    let sum_root = sum.result_representation.as_ref().unwrap();
    assert_eq!(
        sum_root.polynomial_coefficients,
        vec![real(7), real(-6), Real::one()]
    );
    assert_eq!(sum_root.interval.lower, real(4));
    assert_eq!(sum_root.interval.upper, real(5));

    let difference = arithmetic_algebraic_root_representations(
        &rational_three,
        Some(&sqrt_two),
        AlgebraicRootArithmeticOp::Subtract,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        difference.status,
        AlgebraicRootArithmeticStatus::ComputedRepresentation
    );
    let difference_root = difference.result_representation.as_ref().unwrap();
    assert_eq!(
        difference_root.polynomial_coefficients,
        vec![real(7), real(-6), Real::one()]
    );
    assert_eq!(difference_root.interval.lower, real(1));
    assert_eq!(difference_root.interval.upper, real(2));

    let product = arithmetic_algebraic_root_representations(
        &sqrt_two,
        Some(&rational_two),
        AlgebraicRootArithmeticOp::Multiply,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        product.status,
        AlgebraicRootArithmeticStatus::ComputedRepresentation
    );
    let product_root = product.result_representation.as_ref().unwrap();
    assert_eq!(
        product_root.polynomial_coefficients,
        vec![real(-8), Real::zero(), Real::one()]
    );
    assert_eq!(product_root.interval.lower, real(2));
    assert_eq!(product_root.interval.upper, real(4));

    let zero_product = arithmetic_algebraic_root_representations(
        &sqrt_two,
        Some(&rational_zero),
        AlgebraicRootArithmeticOp::Multiply,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        zero_product.status,
        AlgebraicRootArithmeticStatus::ComputedExactRationalWitness
    );
    assert_eq!(zero_product.exact_result, Some(Real::zero()));

    let divided_by_scalar = arithmetic_algebraic_root_representations(
        &sqrt_two,
        Some(&rational_two),
        AlgebraicRootArithmeticOp::Divide,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        divided_by_scalar.status,
        AlgebraicRootArithmeticStatus::ComputedRepresentation
    );
    let divided_root = divided_by_scalar.result_representation.as_ref().unwrap();
    assert_eq!(
        divided_root.polynomial_coefficients,
        vec![(real(-1) / real(2)).unwrap(), Real::zero(), Real::one()]
    );
    assert_eq!(divided_root.interval.lower, (real(1) / real(2)).unwrap());
    assert_eq!(divided_root.interval.upper, Real::one());

    let scalar_divided_by_root = arithmetic_algebraic_root_representations(
        &rational_two,
        Some(&sqrt_two),
        AlgebraicRootArithmeticOp::Divide,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        scalar_divided_by_root.status,
        AlgebraicRootArithmeticStatus::ComputedRepresentation
    );
    let reciprocal_root = scalar_divided_by_root
        .result_representation
        .as_ref()
        .unwrap();
    assert_eq!(
        reciprocal_root.polynomial_coefficients,
        vec![real(4), Real::zero(), real(-2)]
    );
    assert_eq!(reciprocal_root.interval.lower, Real::one());
    assert_eq!(reciprocal_root.interval.upper, real(2));

    let same_sum = arithmetic_algebraic_root_representations(
        &sqrt_two,
        Some(&sqrt_two),
        AlgebraicRootArithmeticOp::Add,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        same_sum.status,
        AlgebraicRootArithmeticStatus::ComputedRepresentation
    );
    let same_sum_root = same_sum.result_representation.as_ref().unwrap();
    assert_eq!(
        same_sum_root.polynomial_coefficients,
        vec![real(-8), Real::zero(), Real::one()]
    );
    assert_eq!(same_sum_root.interval.lower, real(2));
    assert_eq!(same_sum_root.interval.upper, real(4));

    let same_product = arithmetic_algebraic_root_representations(
        &sqrt_two,
        Some(&sqrt_two),
        AlgebraicRootArithmeticOp::Multiply,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        same_product.status,
        AlgebraicRootArithmeticStatus::ComputedExactRationalWitness
    );
    assert_eq!(same_product.exact_result, Some(real(2)));
    assert!(same_product.result_representation.is_none());

    let same_difference = arithmetic_algebraic_root_representations(
        &sqrt_two,
        Some(&sqrt_two),
        AlgebraicRootArithmeticOp::Subtract,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(same_difference.exact_result, Some(Real::zero()));

    let same_quotient = arithmetic_algebraic_root_representations(
        &sqrt_two,
        Some(&sqrt_two),
        AlgebraicRootArithmeticOp::Divide,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(same_quotient.exact_result, Some(Real::one()));

    let sqrt_three = AlgebraicRootRepresentation {
        constraint_index: 4,
        symbol: SymbolId(1),
        polynomial_coefficients: vec![real(-3), Real::zero(), Real::one()],
        ..sqrt_two.clone()
    };
    let independent_sum = arithmetic_algebraic_root_representations(
        &sqrt_two,
        Some(&sqrt_three),
        AlgebraicRootArithmeticOp::Add,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        independent_sum.status,
        AlgebraicRootArithmeticStatus::ComputedRepresentation
    );
    assert_eq!(
        independent_sum
            .result_representation
            .as_ref()
            .unwrap()
            .polynomial_coefficients,
        vec![
            Real::one(),
            Real::zero(),
            real(-10),
            Real::zero(),
            Real::one()
        ]
    );

    let independent_product = arithmetic_algebraic_root_representations(
        &sqrt_two,
        Some(&sqrt_three),
        AlgebraicRootArithmeticOp::Multiply,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        independent_product.status,
        AlgebraicRootArithmeticStatus::ComputedRepresentation
    );

    let independent_quotient = arithmetic_algebraic_root_representations(
        &sqrt_two,
        Some(&sqrt_three),
        AlgebraicRootArithmeticOp::Divide,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        independent_quotient.status,
        AlgebraicRootArithmeticStatus::ComputedRepresentation
    );
}

/// Reopen each binary image in a strict field. The sign and the side
/// of unit magnitude distinguish all four roots of y⁴−10y²+1.
/// Products and quotients must satisfy the unsquared factors of their
/// repeated resultants, with the sign fixed by the operands.
#[test]
fn signed_radical_images_select_the_expected_conjugate() {
    use crate::algebraic_fiber::AlgebraicField;
    use AlgebraicRootArithmeticOp::{Add, Divide, Multiply, Subtract};

    for a in [-1, 1] {
        for b in [-1, 1] {
            let mut left = selected_interval_root(
                vec![real(-2), real(0), real(1)],
                real(a.min(2 * a)),
                real(a.max(2 * a)),
            );
            let mut right = selected_interval_root(
                vec![real(-3), real(0), real(1)],
                real(b.min(2 * b)),
                real(b.max(2 * b)),
            );
            left.interval_index = usize::from(a > 0);
            right.interval_index = usize::from(b > 0);
            right.constraint_index = 1;
            right.symbol = SymbolId(1);
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                // √3 dominates √2, and their difference is less than one.
                for (op, sign, above_one, equation) in [
                    (Add, b, a == b, vec![1, 0, -10, 0, 1]),
                    (Subtract, -b, a != b, vec![1, 0, -10, 0, 1]),
                    (Multiply, a * b, true, vec![-6, 0, 1]),
                    (Divide, a * b, false, vec![-2, 0, 3]),
                ] {
                    let report =
                        arithmetic_algebraic_root_representations(&left, Some(&right), op, policy);
                    assert_eq!(report.operation, op);
                    assert_eq!(
                        report.status,
                        AlgebraicRootArithmeticStatus::ComputedRepresentation
                    );
                    assert!(report.exact_result.is_none());
                    let image = report.result_representation.unwrap();
                    let mut field = AlgebraicField::new(&image).unwrap();
                    for (coefficients, expected) in [
                        (equation, Ordering::Equal),
                        (vec![0, 1], sign.cmp(&0)),
                        (
                            vec![-1, 0, 1],
                            if above_one {
                                Ordering::Greater
                            } else {
                                Ordering::Less
                            },
                        ),
                    ] {
                        let value = field
                            .rational_function(
                                &image,
                                coefficients.into_iter().map(real).collect(),
                                vec![real(1)],
                            )
                            .unwrap();
                        assert_eq!(field.sign(&value).unwrap(), expected, "{a} {op:?} {b}");
                    }
                }
            }
        }
    }
}

/// Horner evaluation yields an exact zero at a point and conservative positive or zero-
/// containing ranges over an isolator.
#[test]
fn algebraic_root_polynomial_evaluation_certifies_witnesses_and_intervals() {
    let rational_root = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-3), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(3),
            upper: real(3),
            exact_root: Some(real(3)),
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let rational = evaluate_polynomial_at_algebraic_root(
        &rational_root,
        &[real(-9), Real::zero(), Real::one()],
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        rational.status,
        AlgebraicRootPolynomialEvaluationStatus::EvaluatedExactRationalWitness
    );
    assert_eq!(rational.exact_value, Some(Real::zero()));
    assert_eq!(rational.sign, Some(Ordering::Equal));

    let sqrt_two = AlgebraicRootRepresentation {
        constraint_index: 1,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-2), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let positive = evaluate_polynomial_at_algebraic_root(
        &sqrt_two,
        &[Real::one(), Real::one()],
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        positive.status,
        AlgebraicRootPolynomialEvaluationStatus::IntervalCertifiedPositive
    );
    assert_eq!(positive.sign, Some(Ordering::Greater));

    let crossing = evaluate_polynomial_at_algebraic_root(
        &sqrt_two,
        &[real(-2), Real::zero(), Real::one()],
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        crossing.status,
        AlgebraicRootPolynomialEvaluationStatus::IntervalContainsZero
    );
    assert_eq!(crossing.sign, None);
}

/// Check rational and general Real evaluation receipts and reject a stale point in both
/// components of a quotient.
#[test]
fn algebraic_root_evaluation_distinguishes_exact_real_values_and_replays_input() {
    let sqrt_two_value = real(2).sqrt().unwrap();
    let sqrt_two = exact_point_representation(0, sqrt_two_value.clone());
    assert!(
        sqrt_two
            .exact_point_witness()
            .unwrap()
            .exact_rational_ref()
            .is_none()
    );

    let exact_real = evaluate_polynomial_at_algebraic_root(
        &sqrt_two,
        &[Real::one(), Real::one()],
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        exact_real.status,
        AlgebraicRootPolynomialEvaluationStatus::EvaluatedExactRealWitness
    );
    assert_eq!(
        compare_reals(
            exact_real.exact_value.as_ref().unwrap(),
            &(Real::one() + &sqrt_two_value),
            PredicatePolicy::STRICT,
        )
        .value(),
        Some(Ordering::Equal)
    );
    assert_eq!(exact_real.sign, Some(Ordering::Greater));

    let defining_zero = evaluate_polynomial_at_algebraic_root(
        &sqrt_two,
        &[real(-2), Real::zero(), Real::one()],
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        defining_zero.status,
        AlgebraicRootPolynomialEvaluationStatus::EvaluatedExactRationalWitness
    );
    assert_eq!(defining_zero.exact_value, Some(Real::zero()));

    let rational_point = exact_point_representation(1, real(3));
    let exact_constant = evaluate_polynomial_at_algebraic_root(
        &rational_point,
        &[Real::pi()],
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        exact_constant.status,
        AlgebraicRootPolynomialEvaluationStatus::EvaluatedExactRealWitness
    );

    let quotient = evaluate_rational_expression_at_algebraic_root(
        &sqrt_two,
        &[Real::one(), Real::one()],
        &[Real::one()],
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        quotient.status,
        AlgebraicRootRationalEvaluationStatus::EvaluatedExactRealWitness
    );
    assert_eq!(
        compare_reals(
            quotient.exact_value.as_ref().unwrap(),
            exact_real.exact_value.as_ref().unwrap(),
            PredicatePolicy::STRICT,
        )
        .value(),
        Some(Ordering::Equal)
    );

    let cancellation = evaluate_rational_expression_at_algebraic_root(
        &sqrt_two,
        &[Real::zero(), Real::one()],
        &[Real::zero(), Real::one()],
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        cancellation.status,
        AlgebraicRootRationalEvaluationStatus::EvaluatedExactRationalWitness
    );
    assert_eq!(cancellation.exact_value, Some(Real::one()));

    let mut stale = sqrt_two;
    stale.polynomial_coefficients[0] = -Real::pi();
    assert!(stale.is_valid());
    let rejected = evaluate_polynomial_at_algebraic_root(
        &stale,
        &[Real::one()],
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        rejected.status,
        AlgebraicRootPolynomialEvaluationStatus::InvalidEvidence
    );
    assert!(rejected.exact_value.is_none());

    let rejected = evaluate_rational_expression_at_algebraic_root(
        &stale,
        &[Real::one()],
        &[Real::one()],
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        rejected.status,
        AlgebraicRootRationalEvaluationStatus::InvalidEvidence
    );
    assert_eq!(
        rejected.numerator.status,
        AlgebraicRootPolynomialEvaluationStatus::InvalidEvidence
    );
    assert_eq!(
        rejected.denominator.status,
        AlgebraicRootPolynomialEvaluationStatus::InvalidEvidence
    );
}

/// Check exact quotient and pole statuses at points, signed interval quotients, and an
/// enclosure crossing a possible pole.
#[test]
fn algebraic_root_rational_evaluation_checks_denominator_domain() {
    let rational_root = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-3), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(3),
            upper: real(3),
            exact_root: Some(real(3)),
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let exact = evaluate_rational_expression_at_algebraic_root(
        &rational_root,
        &[real(1), Real::one()],
        &[real(-1), Real::one()],
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        exact.status,
        AlgebraicRootRationalEvaluationStatus::EvaluatedExactRationalWitness
    );
    assert_eq!(exact.exact_value, Some(real(2)));
    assert_eq!(exact.sign, Some(Ordering::Greater));

    let denominator = crate::test_support::exact_normal_positive();
    let half = ratio(1, 2);
    let numerator = denominator.clone() * &half;
    let policy_exact = evaluate_rational_expression_at_algebraic_root(
        &rational_root,
        core::slice::from_ref(&numerator),
        core::slice::from_ref(&denominator),
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        policy_exact.status,
        AlgebraicRootRationalEvaluationStatus::EvaluatedExactRealWitness
    );
    assert_eq!(
        policy_exact
            .exact_value
            .as_ref()
            .and_then(Real::exact_rational_normal_form),
        half.exact_rational()
    );

    let zero_over_policy_nonzero = evaluate_rational_expression_at_algebraic_root(
        &rational_root,
        &[Real::zero()],
        core::slice::from_ref(&denominator),
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        zero_over_policy_nonzero.status,
        AlgebraicRootRationalEvaluationStatus::EvaluatedExactRationalWitness
    );
    assert_eq!(zero_over_policy_nonzero.exact_value, Some(Real::zero()));
    assert_eq!(zero_over_policy_nonzero.sign, Some(Ordering::Equal));

    let unresolved = evaluate_rational_expression_at_algebraic_root(
        &rational_root,
        &[Real::one()],
        &[crate::test_support::terminal_zero()],
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        unresolved.status,
        AlgebraicRootRationalEvaluationStatus::Undecided
    );

    let zero_denominator = evaluate_rational_expression_at_algebraic_root(
        &rational_root,
        &[Real::one()],
        &[real(-3), Real::one()],
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        zero_denominator.status,
        AlgebraicRootRationalEvaluationStatus::CertifiedZeroDenominator
    );

    let sqrt_two = AlgebraicRootRepresentation {
        constraint_index: 1,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-2), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let policy_interval = evaluate_rational_expression_at_algebraic_root(
        &sqrt_two,
        core::slice::from_ref(&numerator),
        core::slice::from_ref(&denominator),
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        policy_interval.status,
        AlgebraicRootRationalEvaluationStatus::IntervalEvaluated
    );
    let policy_interval = policy_interval
        .interval_value
        .expect("constant quotient interval");
    assert_eq!(
        policy_interval.lower.exact_rational_normal_form(),
        half.exact_rational()
    );
    assert_eq!(
        policy_interval.upper.exact_rational_normal_form(),
        half.exact_rational()
    );

    let interval = evaluate_rational_expression_at_algebraic_root(
        &sqrt_two,
        &[Real::one()],
        &[Real::one(), Real::one()],
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        interval.status,
        AlgebraicRootRationalEvaluationStatus::IntervalEvaluated
    );
    assert_eq!(interval.sign, Some(Ordering::Greater));
    assert!(interval.interval_value.is_some());

    let negative_denominator = evaluate_rational_expression_at_algebraic_root(
        &sqrt_two,
        &[Real::one()],
        &[real(-4), Real::one()],
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        negative_denominator.status,
        AlgebraicRootRationalEvaluationStatus::IntervalEvaluated
    );
    assert_eq!(negative_denominator.sign, Some(Ordering::Less));
    assert_eq!(
        negative_denominator.interval_value,
        Some(AlgebraicPolynomialValueInterval {
            lower: ratio(-1, 2),
            upper: ratio(-1, 3),
        })
    );

    let may_contain_zero = evaluate_rational_expression_at_algebraic_root(
        &sqrt_two,
        &[Real::one()],
        &[real(-1), Real::one()],
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        may_contain_zero.status,
        AlgebraicRootRationalEvaluationStatus::DenominatorMayContainZero
    );
}

/// Substitute into the defining quadratic, transport the selected bounds and reject zero
/// scale.
#[test]
fn algebraic_root_affine_transform_constructs_represented_values() {
    let sqrt_two = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-2), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let transformed = transform_algebraic_root_affine(
        &sqrt_two,
        real(2),
        real(3),
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        transformed.status,
        AlgebraicRootAffineTransformStatus::Transformed
    );
    let representation = transformed.representation.as_ref().unwrap();
    assert_eq!(
        representation.polynomial_coefficients,
        vec![Real::one(), real(-6), Real::one()]
    );
    assert_eq!(representation.interval.lower, real(5));
    assert_eq!(representation.interval.upper, real(7));
    assert!(representation.exact_point_witness().is_none());
    assert!(representation.is_valid());

    let reflected = transform_algebraic_root_affine(
        &sqrt_two,
        real(-1),
        Real::zero(),
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        reflected.status,
        AlgebraicRootAffineTransformStatus::Transformed
    );
    let reflected = reflected.representation.as_ref().unwrap();
    assert_eq!(reflected.interval.lower, real(-2));
    assert_eq!(reflected.interval.upper, real(-1));

    let zero_scale = transform_algebraic_root_affine(
        &sqrt_two,
        Real::zero(),
        real(4),
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        zero_scale.status,
        AlgebraicRootAffineTransformStatus::ZeroScale
    );
}

/// Reflecting the selection of √2 on (1,2] must exclude the foreign root at one after the
/// bounds exchange.
#[test]
fn decreasing_affine_transform_excludes_a_foreign_source_endpoint_root() {
    // P(x) = (x - 1)(x^2 - 2).  The owned interval (1, 2] contains only
    // sqrt(2), while its excluded lower endpoint is another root.  Merely
    // swapping the endpoints after y = -x would incorrectly include -1.
    let source = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(2), real(-2), real(-1), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };

    let report =
        transform_algebraic_root_affine(&source, real(-1), Real::zero(), PredicatePolicy::STRICT);

    assert_eq!(
        report.status,
        AlgebraicRootAffineTransformStatus::Transformed
    );
    let transformed = report.representation.expect("refined reflected root");
    assert!(crate::test_support::real_order(&transformed.interval.upper, &real(-1)).is_lt());
    assert!(matches!(
        refine_isolated_univariate_polynomial_interval(
            &transformed.polynomial_coefficients,
            &transformed.interval,
            RootIsolationConfig {
                policy: PredicatePolicy::STRICT,
                max_interval_width: None,
                max_refinement_steps: 0,
            },
        )
        .status,
        IsolatedRootRefinementStatus::Refined | IsolatedRootRefinementStatus::ExactRoot
    ));
}

/// Reflection must carry a selected root at the included upper bound into the retained
/// image.
#[test]
fn decreasing_affine_transform_retains_an_owned_upper_endpoint_root() {
    let source = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-2), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };

    let report =
        transform_algebraic_root_affine(&source, real(-1), Real::zero(), PredicatePolicy::STRICT);

    assert_eq!(
        report.status,
        AlgebraicRootAffineTransformStatus::Transformed
    );
    let transformed = report.representation.expect("reflected exact root");
    assert_eq!(transformed.interval.lower, real(-2));
    assert_eq!(transformed.interval.upper, real(-2));
    assert_eq!(transformed.interval.exact_root, Some(real(-2)));
}

/// At zero, x² plus the filter prime vanishes only modulo that prime.
/// Compare with a true radical endpoint root. These fixtures test endpoint
/// evaluation alone. Neither half-open interval contains a root.
#[test]
fn endpoint_root_detection_falls_back_after_inconclusive_modular_images() {
    let prime = i64::try_from(ENDPOINT_NONVANISHING_PRIME).unwrap();
    let modular_collision = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![real(prime), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: Real::zero(),
            upper: Real::one(),
            exact_root: None,
            distinct_root_count: 1,
        },
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        validation: AlgebraicRootValidationReport::valid(),
    };
    assert_eq!(
        algebraic_root_interval_endpoints_are_roots(&modular_collision, PredicatePolicy::STRICT,),
        Some(false)
    );

    let sqrt_two = real(2).sqrt().unwrap();
    let exact_real_endpoint = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![-sqrt_two.clone(), Real::one()],
        interval: IsolatedRootInterval {
            lower: sqrt_two,
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        ..modular_collision
    };
    assert_eq!(
        algebraic_root_interval_endpoints_are_roots(&exact_real_endpoint, PredicatePolicy::STRICT,),
        Some(true)
    );
}

/// Transport a radical linear coefficient and check the transformed equation and both
/// bounds.
#[test]
fn algebraic_root_affine_transform_preserves_exact_real_coefficients() {
    let sqrt_two = real(2).sqrt().expect("positive exact square root");
    let source = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![-sqrt_two.clone(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    assert!(source.is_valid());
    assert!(
        source.polynomial_coefficients[0]
            .exact_rational_ref()
            .is_none()
    );

    let transformed =
        transform_algebraic_root_affine(&source, real(2), real(3), PredicatePolicy::STRICT);
    assert_eq!(
        transformed.status,
        AlgebraicRootAffineTransformStatus::Transformed
    );
    let transformed = transformed
        .representation
        .expect("the exact affine image must retain root evidence");
    assert_eq!(
        compare_reals(
            &transformed.polynomial_coefficients[0],
            &(-real(3) - real(2) * sqrt_two),
            PredicatePolicy::STRICT,
        )
        .value(),
        Some(Ordering::Equal)
    );
    assert_eq!(transformed.polynomial_coefficients[1], Real::one());
    assert_eq!(transformed.interval.lower, real(5));
    assert_eq!(transformed.interval.upper, real(7));
    assert!(transformed.is_valid());
}

/// Compare each transformed coefficient and endpoint with the exact formulas for radical
/// scale and π translation.
#[test]
fn algebraic_root_affine_transform_preserves_exact_real_scale_and_offset() {
    let source = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-2), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    let scale = real(2).sqrt().expect("positive exact square root");
    let offset = Real::pi();
    let report = transform_algebraic_root_affine(
        &source,
        scale.clone(),
        offset.clone(),
        PredicatePolicy::STRICT,
    );

    assert_eq!(
        report.status,
        AlgebraicRootAffineTransformStatus::Transformed
    );
    let transformed = report.representation.expect("exact-Real affine image");
    let expected = [
        offset.clone() * offset.clone() - real(4),
        real(-2) * offset.clone(),
        Real::one(),
    ];
    assert_eq!(transformed.polynomial_coefficients.len(), expected.len());
    for (actual, expected) in transformed.polynomial_coefficients.iter().zip(expected) {
        assert_eq!(
            compare_reals(actual, &expected, PredicatePolicy::STRICT).value(),
            Some(Ordering::Equal)
        );
    }
    assert_eq!(
        compare_reals(
            &transformed.interval.lower,
            &(offset.clone() + scale.clone()),
            PredicatePolicy::STRICT,
        )
        .value(),
        Some(Ordering::Equal)
    );
    assert_eq!(
        compare_reals(
            &transformed.interval.upper,
            &(offset + real(2) * scale),
            PredicatePolicy::STRICT,
        )
        .value(),
        Some(Ordering::Equal)
    );
    assert!(transformed.is_valid());
}

/// The image of the point two under radical scale and π translation remains an exact
/// witnessed singleton.
#[test]
fn algebraic_root_affine_transform_retains_an_arbitrary_exact_point_witness() {
    let source = exact_point_representation(0, real(2));
    let scale = real(2).sqrt().unwrap();
    let offset = Real::pi();
    let expected = real(2) * scale.clone() + offset.clone();
    let report = transform_algebraic_root_affine(&source, scale, offset, PredicatePolicy::STRICT);

    assert_eq!(
        report.status,
        AlgebraicRootAffineTransformStatus::Transformed
    );
    let transformed = report.representation.expect("exact-Real point image");
    assert_eq!(transformed.exact_point_witness(), Some(&expected));
    assert_eq!(transformed.interval.lower, expected);
    assert_eq!(transformed.interval.upper, expected);
    assert_eq!(
        validate_algebraic_root_representation(&transformed, PredicatePolicy::STRICT).status,
        AlgebraicRootValidationStatus::Valid
    );
}

/// A saved valid flag cannot authorize an affine image of a root with contradictory live
/// evidence.
#[test]
fn algebraic_root_affine_transform_replays_cached_source_validation_strictly() {
    let mut stale = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-2), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };
    stale.interval.lower = real(3);
    assert!(stale.is_valid());

    let report = transform_algebraic_root_affine(
        &stale,
        Real::one(),
        Real::zero(),
        PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(
        report.status,
        AlgebraicRootAffineTransformStatus::InvalidEvidence
    );
    assert!(report.representation.is_none());
}

/// Translate x¹²⁸−2 and check every output coefficient against an independent arbitrary-
/// width binomial recurrence.
#[test]
fn algebraic_root_affine_transform_handles_degree_128_without_machine_binomials() {
    let mut polynomial = vec![Real::zero(); 129];
    polynomial[0] = real(-2);
    polynomial[128] = Real::one();
    let source = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: polynomial.clone(),
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    };

    let report =
        transform_algebraic_root_affine(&source, Real::one(), Real::one(), PredicatePolicy::STRICT);

    assert_eq!(
        report.status,
        AlgebraicRootAffineTransformStatus::Transformed
    );
    let transformed = report.representation.expect("degree-128 affine image");
    let mut expected = Vec::with_capacity(129);
    let mut binomial = BigUint::from(1_u8);
    for power in 0..=128_usize {
        let mut coefficient = BigInt::from(binomial.clone());
        if (128 - power) % 2 == 1 {
            coefficient = -coefficient;
        }
        if power == 0 {
            coefficient -= 2;
        }
        expected.push(Real::from(Rational::from_bigint(coefficient)));
        if power < 128 {
            binomial = binomial * BigUint::from(128 - power) / BigUint::from(power + 1);
        }
    }
    assert_eq!(transformed.polynomial_coefficients, expected);
    assert_eq!(transformed.interval.lower, real(2));
    assert_eq!(transformed.interval.upper, real(3));
    assert!(transformed.is_valid());
}

/// The middle coefficient of (y−1)^70 exceeds both i64 and u64.
#[test]
fn affine_reference_preserves_large_binomial_coefficients() {
    let mut source = vec![Real::zero(); 71];
    source[70] = Real::one();
    let result = affine_transformed_polynomial_power_sum(
        &source,
        &Real::one(),
        &Real::one(),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let expected = Rational::from_bigint(num::BigInt::from(-112186277816662845432_i128));
    assert_eq!(result[35], Real::from(expected));
}

/// Compare homogeneous Horner substitution coefficient by coefficient with the retained
/// rational power-sum formula.
#[test]
fn affine_homogeneous_horner_matches_retained_power_sum() {
    let polynomial = [real(-7), real(3), Real::zero(), real(-2), real(5), real(1)];
    let scale = real(2);
    let offset = real(-1);
    let horner =
        affine_transformed_polynomial(&polynomial, &scale, &offset, PredicatePolicy::STRICT)
            .expect("affine coefficient storage")
            .unwrap();
    let power_sum = affine_transformed_polynomial_power_sum(
        &polynomial,
        &scale,
        &offset,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(horner, power_sum);
}

/// Compare Horner and power-sum coefficients by strict equality on a polynomial containing
/// π and √2.
#[test]
fn affine_exact_real_horner_matches_retained_power_sum() {
    let sqrt_two = real(2).sqrt().expect("positive exact square root");
    let polynomial = [
        -sqrt_two.clone(),
        Real::pi(),
        Real::zero(),
        sqrt_two,
        Real::one(),
    ];
    let scale = real(2);
    let offset = real(-1);
    let horner =
        affine_transformed_polynomial(&polynomial, &scale, &offset, PredicatePolicy::STRICT)
            .expect("affine coefficient storage")
            .unwrap();
    let power_sum = affine_transformed_polynomial_power_sum(
        &polynomial,
        &scale,
        &offset,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(horner.len(), power_sum.len());
    for (horner, power_sum) in horner.iter().zip(&power_sum) {
        assert_eq!(
            compare_reals(horner, power_sum, PredicatePolicy::STRICT).value(),
            Some(Ordering::Equal)
        );
    }
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    /// Compare affine substitution algorithms on small integer polynomials with nonzero
    /// leading coefficient and nonzero scale.
    #[test]
    fn generated_rational_affine_horner_matches_retained_power_sum(
        coefficients in prop::collection::vec(-8_i16..=8, 1..7),
        scale in (-5_i16..=5).prop_filter("nonzero affine scale", |value| *value != 0),
        offset in -5_i16..=5,
    ) {
        prop_assume!(coefficients.last().is_some_and(|coefficient| *coefficient != 0));
        let polynomial = coefficients
            .into_iter()
            .map(|coefficient| real(i64::from(coefficient)))
            .collect::<Vec<_>>();
        let scale = real(i64::from(scale));
        let offset = real(i64::from(offset));
        let horner = affine_transformed_polynomial(
            &polynomial,
            &scale,
            &offset,
            PredicatePolicy::STRICT,
        ).expect("affine coefficient storage");
        let power_sum = affine_transformed_polynomial_power_sum(
            &polynomial,
            &scale,
            &offset,
            PredicatePolicy::STRICT,
        );

        prop_assert_eq!(horner, power_sum);
    }

    /// Compare coefficients under exact substitution for generated polynomials over
    /// rational multiples of one and √2.
    #[test]
    fn generated_affine_exact_real_horner_matches_retained_power_sum(
        coefficient_pairs in prop::collection::vec((-3_i8..=3, -3_i8..=3), 1..6),
    ) {
        let sqrt_two = real(2).sqrt().expect("positive exact square root");
        let polynomial = coefficient_pairs
            .into_iter()
            .map(|(rational, radical)| {
                real(i64::from(rational)) + real(i64::from(radical)) * sqrt_two.clone()
            })
            .collect::<Vec<_>>();
        let scale = real(2);
        let offset = real(-1);
        let horner = affine_transformed_polynomial(
            &polynomial,
            &scale,
            &offset,
            PredicatePolicy::STRICT,
        ).expect("affine coefficient storage");
        let power_sum = affine_transformed_polynomial_power_sum(
            &polynomial,
            &scale,
            &offset,
            PredicatePolicy::STRICT,
        );

        prop_assert!(horner.is_some());
        prop_assert!(power_sum.is_some());
        let horner = horner.unwrap();
        let power_sum = power_sum.unwrap();
        prop_assert_eq!(horner.len(), power_sum.len());
        for (horner, power_sum) in horner.iter().zip(&power_sum) {
            prop_assert_eq!(
                compare_reals(horner, power_sum, PredicatePolicy::STRICT).value(),
                Some(Ordering::Equal)
            );
        }
    }

    /// Check endpoint-root detection against integer Horner evaluation.
    /// The endpoints can occur in either order and need not isolate a root.
    #[test]
    fn generated_endpoint_root_detection_matches_integer_horner(
        coefficients in prop::collection::vec(-8_i8..=8, 2..7),
        lower in -8_i8..=8,
        upper in -8_i8..=8,
    ) {
        prop_assume!(coefficients.last().is_some_and(|coefficient| *coefficient != 0));
        let evaluate = |point: i8| {
            coefficients.iter().rev().fold(0_i128, |value, coefficient| {
                value * i128::from(point) + i128::from(*coefficient)
            })
        };
        let expected = evaluate(lower) == 0 || evaluate(upper) == 0;
        let root = AlgebraicRootRepresentation {
            constraint_index: 0,
            symbol: SymbolId(0),
            interval_index: 0,
            polynomial_coefficients: coefficients
                .iter()
                .map(|coefficient| real(i64::from(*coefficient)))
                .collect(),
            interval: IsolatedRootInterval {
                lower: real(i64::from(lower)),
                upper: real(i64::from(upper)),
                exact_root: None,
                distinct_root_count: 1,
            },
            validation: AlgebraicRootValidationReport::valid(),
        };

        prop_assert_eq!(
            algebraic_root_interval_endpoints_are_roots(
                &root,
                PredicatePolicy::STRICT,
            ),
            Some(expected)
        );
    }

    /// Adding a generated square root to π plus an integer must preserve the general Real
    /// witness and its exact expression.
    #[test]
    fn generated_exact_real_point_arithmetic_never_claims_rational_witness(
        radicand in 1_u16..=64,
        integer_offset in -8_i16..=8,
    ) {
        let left_value = real(i64::from(radicand)).sqrt().unwrap();
        let right_value = Real::pi() + real(i64::from(integer_offset));
        let expected = left_value.clone() + right_value.clone();
        prop_assert!(expected.exact_rational_ref().is_none());
        let left = exact_point_representation(0, left_value);
        let right = exact_point_representation(1, right_value);

        let report = arithmetic_algebraic_root_representations(
            &left,
            Some(&right),
            AlgebraicRootArithmeticOp::Add,
            PredicatePolicy::STRICT,
        );

        prop_assert_eq!(
            report.status,
            AlgebraicRootArithmeticStatus::ComputedExactRealWitness
        );
        prop_assert_eq!(report.exact_result.as_ref(), Some(&expected));
        prop_assert!(report.result_representation.is_none());
    }
}

proptest! {
    /// Isolate x−r for generated integers and check the represented selection against its
    /// original linear equation.
    #[test]
    fn generated_linear_roots_become_valid_represented_intervals(root in -64_i16..=64) {
        let root = i64::from(root);
        let x = Expr::symbol(SymbolId(0), "x");
        let mut problem = Problem::default();
        problem.add_variable("x", real(0));
        problem.add_constraint(Constraint::equality(
            "generated linear root",
            x - Expr::int(root),
        ));

        let reports = represent_univariate_algebraic_roots(
            &problem.analyze(),
            RootIsolationConfig::default(),
        );

        prop_assert_eq!(reports.len(), 1);
        prop_assert_eq!(
            &reports[0].status,
            &AlgebraicRootRepresentationStatus::Represented
        );
        prop_assert_eq!(reports[0].roots.len(), 1);
        prop_assert!(reports[0].roots[0].is_valid());
        prop_assert_eq!(
            &reports[0].roots[0].polynomial_coefficients,
            &vec![real(-root), Real::one()]
        );
    }

    /// Use signed integer order as an independent oracle for direct comparisons of
    /// generated rational witnesses.
    #[test]
    fn generated_rational_witness_comparisons_match_integer_order(
        left in -64_i16..=64,
        right in -64_i16..=64,
    ) {
        let left = i64::from(left);
        let right = i64::from(right);
        let left_root = exact_point_representation(0, real(left));
        let right_root = exact_point_representation(1, real(right));

        let report = compare_algebraic_root_representations(
            &left_root,
            &right_root,
            PredicatePolicy::APPROXIMATE_512,
        );

        prop_assert_eq!(report.status, AlgebraicRootComparisonStatus::Compared);
        prop_assert_eq!(report.ordering, Some(left.cmp(&right)));
    }

    /// Refinement comparison must give the integer ordering of two point witnesses without
    /// consuming a refinement round.
    #[test]
    fn generated_refinement_comparison_preserves_rational_witness_order(
        left in -16_i16..=16,
        right in -16_i16..=16,
    ) {
        let left = i64::from(left);
        let right = i64::from(right);
        let left_root = exact_point_representation(0, real(left));
        let right_root = exact_point_representation(1, real(right));

        let report = compare_algebraic_root_representations_with_refinement(
            &left_root,
            &right_root,
            AlgebraicRootRefinementComparisonConfig::default(),
        );

        prop_assert_eq!(report.comparison.status, AlgebraicRootComparisonStatus::Compared);
        prop_assert_eq!(report.comparison.ordering, Some(left.cmp(&right)));
        prop_assert_eq!(report.refinement_rounds, 0);
    }

    /// Compare point addition and subtraction to integer arithmetic and check the exact
    /// quotient when the divisor is nonzero.
    #[test]
    fn generated_rational_witness_arithmetic_matches_integer_arithmetic(
        left in -32_i16..=32,
        right in -32_i16..=32,
    ) {
        let left = i64::from(left);
        let right = i64::from(right);
        let left_root = exact_point_representation(0, real(left));
        let right_root = exact_point_representation(1, real(right));

        let sum = arithmetic_algebraic_root_representations(
            &left_root,
            Some(&right_root),
            AlgebraicRootArithmeticOp::Add,
            PredicatePolicy::APPROXIMATE_512,
        );
        let difference = arithmetic_algebraic_root_representations(
            &left_root,
            Some(&right_root),
            AlgebraicRootArithmeticOp::Subtract,
            PredicatePolicy::APPROXIMATE_512,
        );
        let quotient = if right != 0 {
            Some(arithmetic_algebraic_root_representations(
                &left_root,
                Some(&right_root),
                AlgebraicRootArithmeticOp::Divide,
                PredicatePolicy::APPROXIMATE_512,
            ))
        } else {
            None
        };

        prop_assert_eq!(sum.exact_result, Some(real(left + right)));
        prop_assert_eq!(difference.exact_result, Some(real(left - right)));
        if let Some(quotient) = quotient {
            prop_assert_eq!(
                quotient.exact_result,
                Some((real(left) / real(right)).unwrap())
            );
        }
    }

    /// Check reflection of arbitrary quadratic data. When an endpoint
    /// is a root, use Vieta’s formula to count distinct owned roots
    /// before checking the reflected selection or the rejection.
    #[test]
    fn generated_interval_only_negation_reflects_polynomial_and_interval(
        lower in -32_i16..=31,
        width in 1_i16..=32,
        constant in -16_i16..=16,
        linear in -16_i16..=16,
        quadratic in 1_i16..=16,
    ) {
        let lower = i64::from(lower);
        let upper = lower + i64::from(width);
        let constant = i64::from(constant);
        let linear = i64::from(linear);
        let quadratic = i64::from(quadratic);
        let root = AlgebraicRootRepresentation {
            constraint_index: 0,
            symbol: SymbolId(0),
            interval_index: 0,
            polynomial_coefficients: vec![real(constant), real(linear), real(quadratic)],
            interval: IsolatedRootInterval {
                lower: real(lower),
                upper: real(upper),
                exact_root: None,
                distinct_root_count: 1,
            },
            validation: AlgebraicRootValidationReport::valid(),
        };

        let report = arithmetic_algebraic_root_representations(
            &root,
            None,
            AlgebraicRootArithmeticOp::Negate,
            PredicatePolicy::APPROXIMATE_512,
        );

        // At an integer endpoint root, Vieta gives the second root with
        // denominator quadratic. Count distinct owned roots independently.
        let endpoint = [lower, upper]
            .into_iter()
            .find(|&x| (quadratic * x + linear) * x + constant == 0);
        let mut owned = Vec::new();
        if let Some(x) = endpoint {
            let numerators = [quadratic * x, -linear - quadratic * x];
            owned.extend(numerators.into_iter().filter(|&n| {
                quadratic * lower < n && n <= quadratic * upper
            }));
            owned.dedup();
            if owned.len() != 1 {
                prop_assert_eq!(report.status, AlgebraicRootArithmeticStatus::InvalidEvidence);
                prop_assert!(report.result_representation.is_none());
                return Ok(());
            }
        }
        prop_assert_eq!(report.status, AlgebraicRootArithmeticStatus::ComputedRepresentation);
        let representation = report.result_representation.as_ref().unwrap();
        prop_assert_eq!(
            &representation.polynomial_coefficients,
            &vec![real(constant), real(-linear), real(quadratic)]
        );
        if let Some(n) = owned.first() {
            let expected = (real(-n) / real(quadratic)).unwrap();
            let interval = &representation.interval;
            prop_assert!(crate::test_support::real_order(&real(-upper), &interval.lower).is_le() && crate::test_support::real_order(&interval.upper, &real(-lower)).is_le());
            if let Some(point) = representation.exact_point_witness() {
                prop_assert_eq!(point, &expected);
            } else {
                prop_assert!(crate::test_support::real_order(&interval.lower, &expected).is_lt() && crate::test_support::real_order(&expected, &interval.upper).is_le());
            }
            prop_assert!(crate::algebraic_fiber::AlgebraicField::new(representation).is_ok());
        } else {
            prop_assert_eq!(&representation.interval.lower, &real(-upper));
            prop_assert_eq!(&representation.interval.upper, &real(-lower));
            prop_assert!(representation.exact_point_witness().is_none());
        }
    }

    /// Translate a quadratic with a declared singleton count and check the expanded
    /// coefficients and both bounds by integer arithmetic.
    #[test]
    fn generated_interval_only_addition_by_rational_scalar_matches_affine_transform(
        lower in -24_i16..=23,
        width in 1_i16..=24,
        constant in -12_i16..=12,
        linear in -12_i16..=12,
        quadratic in 1_i16..=12,
        offset in -12_i16..=12,
    ) {
        let lower = i64::from(lower);
        let upper = lower + i64::from(width);
        let offset = i64::from(offset);
        let constant = i64::from(constant);
        let linear = i64::from(linear);
        let quadratic = i64::from(quadratic);
        let root = AlgebraicRootRepresentation {
            constraint_index: 0,
            symbol: SymbolId(0),
            interval_index: 0,
            polynomial_coefficients: vec![
                real(constant),
                real(linear),
                real(quadratic),
            ],
            interval: IsolatedRootInterval {
                lower: real(lower),
                upper: real(upper),
                exact_root: None,
                distinct_root_count: 1,
            },
            validation: AlgebraicRootValidationReport::valid(),
        };
        let scalar = exact_point_representation(1, real(offset));

        let arithmetic = arithmetic_algebraic_root_representations(
            &root,
            Some(&scalar),
            AlgebraicRootArithmeticOp::Add,
            PredicatePolicy::APPROXIMATE_512,
        );
        let affine = transform_algebraic_root_affine(
            &root,
            Real::one(),
            real(offset),
            PredicatePolicy::APPROXIMATE_512,
        );

        prop_assert_eq!(
            arithmetic.status,
            AlgebraicRootArithmeticStatus::ComputedRepresentation
        );
        prop_assert_eq!(affine.status, AlgebraicRootAffineTransformStatus::Transformed);
        prop_assert_eq!(&arithmetic.result_representation, &affine.representation);
        let image = arithmetic.result_representation.unwrap();
        // Substitute x = y − offset directly into the quadratic.
        prop_assert_eq!(image.polynomial_coefficients, vec![
            real(constant - linear * offset + quadratic * offset * offset),
            real(linear - 2 * quadratic * offset),
            real(quadratic),
        ]);
        prop_assert_eq!(image.interval.lower, real(lower + offset));
        prop_assert_eq!(image.interval.upper, real(upper + offset));
        prop_assert_eq!(image.interval.distinct_root_count, 1);
        prop_assert!(image.interval.exact_root.is_none());
    }

    /// The exact product enclosure of two generated intervals must attain the minimum and
    /// maximum of all four endpoint products.
    #[test]
    fn generated_rational_interval_product_matches_all_endpoint_products(
        left_first in -32_i16..=32,
        left_second in -32_i16..=32,
        right_first in -32_i16..=32,
        right_second in -32_i16..=32,
    ) {
        let left_lower = Rational::new(i64::from(left_first.min(left_second)));
        let left_upper = Rational::new(i64::from(left_first.max(left_second)));
        let right_lower = Rational::new(i64::from(right_first.min(right_second)));
        let right_upper = Rational::new(i64::from(right_first.max(right_second)));
        let (lower, upper) = rational_interval_product(
            &left_lower,
            &left_upper,
            &right_lower,
            &right_upper,
        );
        let products = [
            &left_lower * &right_lower,
            &left_lower * &right_upper,
            &left_upper * &right_lower,
            &left_upper * &right_upper,
        ];
        let mut expected_lower = products[0].clone();
        let mut expected_upper = products[0].clone();
        for product in &products[1..] {
            if product < &expected_lower {
                expected_lower = product.clone();
            }
            if product > &expected_upper {
                expected_upper = product.clone();
            }
        }

        prop_assert_eq!(lower, expected_lower);
        prop_assert_eq!(upper, expected_upper);
    }

    /// Check the exact quadratic value at a generated integer point against direct integer
    /// arithmetic.
    #[test]
    fn generated_rational_witness_polynomial_evaluation_matches_integer_arithmetic(
        root in -32_i16..=32,
        constant in -32_i16..=32,
        linear in -16_i16..=16,
        quadratic in -8_i16..=8,
    ) {
        let root = i64::from(root);
        let constant = i64::from(constant);
        let linear = i64::from(linear);
        let quadratic = i64::from(quadratic);
        let represented = exact_point_representation(0, real(root));

        let report = evaluate_polynomial_at_algebraic_root(
            &represented,
            &[real(constant), real(linear), real(quadratic)],
            PredicatePolicy::APPROXIMATE_512,
        );

        prop_assert_eq!(
            report.status,
            AlgebraicRootPolynomialEvaluationStatus::EvaluatedExactRationalWitness
        );
        prop_assert_eq!(
            report.exact_value,
            Some(real(constant + linear * root + quadratic * root * root))
        );
    }

    /// Check a ratio of linear evaluations against the exact fraction computed from the
    /// generated integer coefficients.
    #[test]
    fn generated_rational_witness_rational_evaluation_matches_integer_arithmetic(
        root in -24_i16..=24,
        numerator_constant in -24_i16..=24,
        numerator_linear in -12_i16..=12,
        denominator_constant in -24_i16..=24,
        denominator_linear in -12_i16..=12,
    ) {
        let root = i64::from(root);
        let numerator_constant = i64::from(numerator_constant);
        let numerator_linear = i64::from(numerator_linear);
        let denominator_constant = i64::from(denominator_constant);
        let denominator_linear = i64::from(denominator_linear);
        let denominator = denominator_constant + denominator_linear * root;
        prop_assume!(denominator != 0);
        let represented = exact_point_representation(0, real(root));

        let report = evaluate_rational_expression_at_algebraic_root(
            &represented,
            &[real(numerator_constant), real(numerator_linear)],
            &[real(denominator_constant), real(denominator_linear)],
            PredicatePolicy::APPROXIMATE_512,
        );

        prop_assert_eq!(
            report.status,
            AlgebraicRootRationalEvaluationStatus::EvaluatedExactRationalWitness
        );
        prop_assert_eq!(
            report.exact_value,
            Some((real(numerator_constant + numerator_linear * root) / real(denominator)).unwrap())
        );
    }

    /// For an invertible integer affine map, check the point value, linear equation,
    /// singleton bounds and admission of its image.
    #[test]
    fn generated_rational_witness_affine_transform_preserves_exact_root(
        root in -32_i16..=32,
        scale in (-12_i16..=12).prop_filter("nonzero affine scale", |value| *value != 0),
        offset in -32_i16..=32,
    ) {
        let root = i64::from(root);
        let scale = i64::from(scale);
        let offset = i64::from(offset);
        let represented = exact_point_representation(0, real(root));

        let report = transform_algebraic_root_affine(
            &represented,
            real(scale),
            real(offset),
            PredicatePolicy::APPROXIMATE_512,
        );

        prop_assert_eq!(report.status, AlgebraicRootAffineTransformStatus::Transformed);
        let transformed = report.representation.as_ref().unwrap();
        let expected = scale * root + offset;
        let expected = real(expected);
        prop_assert_eq!(transformed.exact_point_witness(), Some(&expected));
        prop_assert_eq!(
            &transformed.polynomial_coefficients,
            &vec![-expected.clone(), Real::one()]
        );
        prop_assert_eq!(&transformed.interval.lower, &expected);
        prop_assert_eq!(&transformed.interval.upper, &expected);
        prop_assert!(transformed.is_valid());
    }
}

/// A valid image at zero with an unresolved upper endpoint needs a
/// dyadic enclosure. Denial must reach the image caller before publication.
/// The original selector must still validate on a larger-budget retry.
#[test]
fn derivative_transport_enclosure_retries() {
    use crate::work_budget::{WorkBudget, WorkKind, with_budget};
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut image = exact_point_representation(4, real(0));
        image.interval.upper = crate::test_support::positive_below_terminal_precision();
        let stopped = with_budget(WorkBudget::ZERO, || {
            assert_eq!(
                validate_transported_root_image(&mut image, policy),
                Err(UncertaintyReason::BudgetExhausted)
            );
            assert_eq!(
                image.validation.status,
                AlgebraicRootValidationStatus::Undecided
            );
        });
        assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::RootRefinement);
        validate_transported_root_image(&mut image, policy).unwrap();
        assert!(image.is_valid());
        assert_eq!(image.constraint_index, 4);
        assert_eq!(image.polynomial_coefficients, [real(0), real(1)]);
        assert_eq!(image.interval.exact_root, Some(real(0)));
    }
}

/// An easy proof never asks about continuation. A symbolic source
/// keeps its eight short batches. Cumulative rational depth doubles
/// while the next total remains representable.
#[test]
fn image_batch_depth_is_lazy_and_checked() {
    let mut batches = image_refinement_batches(|| panic!("unexpected continuation"));
    for _ in 0..8 {
        assert_eq!(batches.next(), Some(8));
    }
    assert_eq!(
        image_refinement_batches(|| false).collect::<Vec<_>>(),
        [8; 8]
    );
    let mut total = 0usize;
    for (index, batch) in image_refinement_batches(|| true).enumerate() {
        assert_eq!(batch, if index < 8 { 8 } else { total });
        total = total.checked_add(batch).unwrap();
    }
    assert_eq!(total, 1usize << (usize::BITS - 1));
}
