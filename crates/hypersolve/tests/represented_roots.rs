//! Exact values, intervals, ratios and tensor images built from represented
//! algebraic roots.
//!
//! Expected values come from closed forms and hand-derived polynomial relations.
//! The shared oracle checks exact witnesses, rational Sturm counts and low-degree
//! nonrational selections. Separate assertions exercise uncertainty and exhaustion.

/// Shared exact fixtures, independent polynomial checks and recording contexts.
#[path = "support/represented_roots.rs"]
mod support;

use std::cmp::Ordering;

use hyperreal::{Real, RealSign};
use hypersolve::classification::{Classification, UncertaintyReason};
use hypersolve::work_budget::{self, WorkBudget, WorkKind};
use hypersolve::*;
use support::*;

/// The minimal polynomial `x^3 - 2` of `cbrt(2)`.
const CBRT2: &[i64] = &[-2, 0, 0, 1];

// Univariate coordinates.

/// Select each conjugate of √2 from its own box and carry the source indices.
#[test]
fn univariate_coordinates_select_the_strictly_monotone_root() {
    let mut provenance = sqrt2();
    provenance.constraint_index = 7;
    provenance.symbol = SymbolId(3);
    provenance.interval_index = 2;

    let positive = decided(represented_univariate_coordinate(
        &ints(&[-2, 0, 1]),
        &int(1),
        &int(2),
        &provenance,
    ));
    assert_selects(&positive, &sqrt(2));
    assert_eq!(positive.constraint_index, 7);
    assert_eq!(positive.symbol, SymbolId(3));
    assert_eq!(positive.interval_index, 2);

    let negative = decided(represented_univariate_coordinate(
        &ints(&[-2, 0, 1]),
        &int(-2),
        &int(-1),
        &provenance,
    ));
    assert_selects(&negative, &-sqrt(2));
}

/// Distinguish two increasing quadratics on [2, 3] by their endpoint values. Replay
/// the lower-endpoint solution through the interval refiner.
#[test]
fn univariate_coordinates_reject_intervals_without_a_root() {
    // x^2 - 2 is strictly increasing on [2, 3] but positive at both ends,
    // so the interval holds no root; publishing one would be a wrong answer.
    let provenance = sqrt2();
    assert_eq!(
        uncertain(represented_univariate_coordinate(
            &ints(&[-2, 0, 1]),
            &int(2),
            &int(3),
            &provenance,
        )),
        UncertaintyReason::Unsupported
    );
    // A root at an endpoint still exists: x^2 - 4 on [2, 3] selects 2.
    let endpoint = decided(represented_univariate_coordinate(
        &ints(&[-4, 0, 1]),
        &int(2),
        &int(3),
        &provenance,
    ));
    assert_selects(&endpoint, &int(2));
    assert_eq!(endpoint.polynomial_coefficients, ints(&[-4, 0, 1]));
    let report = refine_isolated_univariate_polynomial_interval(
        &endpoint.polynomial_coefficients,
        &endpoint.interval,
        RootIsolationConfig {
            policy: PredicatePolicy::STRICT,
            max_interval_width: None,
            max_refinement_steps: 1,
        },
    );
    assert_eq!(report.status, IsolatedRootRefinementStatus::ExactRoot);
    assert_eq!(report.refined_interval.unwrap().exact_root, Some(int(2)));
}

/// Accept a singleton at √2 only when its equation vanishes there.
#[test]
fn univariate_point_coordinates_replay_the_polynomial_exactly() {
    let provenance = sqrt2();
    let point = decided(represented_univariate_coordinate(
        &ints(&[-2, 0, 1]),
        &sqrt(2),
        &sqrt(2),
        &provenance,
    ));
    assert_selects(&point, &sqrt(2));
    assert_equal(point.exact_point_witness().unwrap(), &sqrt(2));

    // 3/2 is not a root of x^2 - 2: (3/2)^2 - 2 = 1/4.
    assert_eq!(
        uncertain(represented_univariate_coordinate(
            &ints(&[-2, 0, 1]),
            &q(3, 2),
            &q(3, 2),
            &provenance,
        )),
        UncertaintyReason::Predicate
    );
}

/// Distinguish bad equations from boxes that cannot certify a unique monotone root.
#[test]
fn univariate_coordinates_reject_constant_reversed_and_non_monotone_inputs() {
    let provenance = sqrt2();
    for coefficients in [vec![], ints(&[5])] {
        assert_eq!(
            uncertain(represented_univariate_coordinate(
                &coefficients,
                &int(1),
                &int(2),
                &provenance,
            )),
            UncertaintyReason::Unsupported
        );
    }
    assert_eq!(
        uncertain(represented_univariate_coordinate(
            &ints(&[-2, 0, 1]),
            &int(2),
            &int(1),
            &provenance,
        )),
        UncertaintyReason::Predicate
    );
    // [-2, 2] holds both square roots of two; the derivative 2x changes sign.
    assert_eq!(
        uncertain(represented_univariate_coordinate(
            &ints(&[-2, 0, 1]),
            &int(-2),
            &int(2),
            &provenance,
        )),
        UncertaintyReason::Predicate
    );
    // A stored zero leading coefficient is a malformed defining polynomial,
    // even though the remaining terms are monotone on [1, 2].
    assert_eq!(
        uncertain(represented_univariate_coordinate(
            &ints(&[-2, 0, 1, 0]),
            &int(1),
            &int(2),
            &provenance,
        )),
        UncertaintyReason::Unsupported
    );
}

/// For x²(x−1) the repeated root at zero belongs only to the left partition.
/// On the right the represented value is one, including when it is an endpoint.
#[test]
fn repeated_partition_endpoint_keeps_the_selected_root() {
    let coefficients = [0, 0, -1, 1];
    let polynomial = coefficients.map(hyperreal::Rational::new);
    let at = hyperreal::Rational::new;
    for (lower, upper, expected) in [(-1, 0, 1), (0, 1, 1), (-1, 1, 2), (1, 2, 0)] {
        assert_eq!(
            sturm_root_count(&polynomial, &at(lower), &at(upper)),
            expected
        );
    }
    let source = root(&coefficients, int(0), int(1));
    assert_selects(&source, &int(1));
    assert_selects(
        decided(decided(RepresentedRootRefinement::new(&source)).refine_to(8)),
        &int(1),
    );
}

/// An unwitnessed positive-width partition cannot select its lower endpoint,
/// even when that endpoint solves the defining equation exactly.
#[test]
#[cfg_attr(
    panic = "unwind",
    should_panic(expected = "the expected value is the excluded lower endpoint")
)]
fn oracle_rejects_an_excluded_lower_root() {
    let root = unchecked_root(ints(&[0, 1]), int(0), int(1));
    assert_eq!(
        check_selection(&root, &int(0), None),
        Err(OwnershipError::ExcludedLowerEndpoint)
    );
    #[cfg(panic = "unwind")]
    assert_selects(&root, &int(0));
}

/// Check singleton and half-open uniqueness over irrational coefficients
/// using linear incidence, a double root and a distinct excluded lower root.
#[test]
fn oracle_distinguishes_repeated_and_excluded_quadratic_roots() {
    let r = sqrt(2);
    assert_selects(&point_isolator(&[-2, 0, 1], r.clone()), &r);
    let linear = unchecked_root(vec![-r.clone(), int(1)], int(0), int(2));
    assert_selects(&linear, &r);
    let repeated = unchecked_root(vec![int(2), int(-2) * &r, int(1)], int(1), int(2));
    assert_selects(&repeated, &r);
    let partition = unchecked_root(vec![int(0), -r.clone(), int(1)], int(0), int(2));
    assert_selects(&partition, &r);
}

/// An exact witness includes a root at the lower end of a closed bracket.
/// A second root at its upper end makes the claimed count invalid.
#[test]
#[cfg_attr(panic = "unwind", should_panic(expected = "owned distinct-root count"))]
fn oracle_rejects_a_witnessed_box_with_two_roots() {
    let mut both = unchecked_root(ints(&[0, -1, 1]), int(0), int(1));
    both.interval.exact_root = Some(int(0));
    assert_eq!(
        check_selection(&both, &int(0), None),
        Err(OwnershipError::RootCount(2))
    );
    #[cfg(panic = "unwind")]
    assert_selects(&both, &int(0));
}

/// A reported non-unit interval and a reversed interval can both have opposite
/// endpoint signs. Neither selects the midpoint as a new exact witness.
#[test]
fn malformed_sign_brackets_cannot_publish_a_midpoint() {
    let mut invalid_count = exact(&int(0));
    invalid_count.polynomial_coefficients = ints(&[0, -1, 0, 1]);
    invalid_count.interval = IsolatedRootInterval {
        lower: int(-2),
        upper: int(2),
        distinct_root_count: 3,
        exact_root: None,
    };
    let mut reversed = root(&[-1, 0, 4], int(0), int(1));
    std::mem::swap(&mut reversed.interval.lower, &mut reversed.interval.upper);
    for source in [invalid_count, reversed] {
        assert!(source.is_valid()); // Stale status from before the edit.
        assert_ne!(
            validate_algebraic_root_representation(&source, PredicatePolicy::STRICT).status,
            AlgebraicRootValidationStatus::Valid
        );
        let mut refinement = decided(RepresentedRootRefinement::new(&source));
        for target in [1, 4] {
            assert_eq!(decided(refinement.refine_to(target)), &source);
            assert_eq!(decided(refine_source_bounds(&source, target)), source);
        }
    }
}

// Refinement.

/// Cube the refined endpoints to certify that they still straddle two.
#[test]
fn refined_roots_shrink_their_isolator_around_the_same_root() {
    let source = cbrt2();
    assert_eq!(decided(refine_source_bounds(&source, 0)), source);
    let point = exact(&int(3));
    assert_eq!(decided(refine_source_bounds(&point, 16)), point);

    let refined = decided(refine_source_bounds(&source, 12));
    assert_selects_root_of(&refined, &cbrt(2), CBRT2);
    let width = rational(&refined.interval.upper) - rational(&refined.interval.lower);
    assert!(width < hyperreal::Rational::fraction(1, 64).unwrap());
    // Cubes of the endpoints bracket two.
    let lower = rational(&refined.interval.lower);
    let upper = rational(&refined.interval.upper);
    assert!(&(&lower * &lower) * &lower < hyperreal::Rational::new(2));
    assert!(&(&upper * &upper) * &upper > hyperreal::Rational::new(2));
}

/// Denial on the cubic stops both the first and the repeated request.
/// A fresh scope can still copy the original selection and narrow it.
#[test]
fn exhausted_refinement_budgets_stop_both_queries() {
    let source = cbrt2();
    let mut results = Vec::new();
    let outcome = work_budget::with_budget(WorkBudget::ZERO, || {
        results.push(uncertain(refine_source_bounds(&source, 8)));
        results.push(uncertain(refine_source_bounds(&source, 8)));
    });
    let error = outcome.result.unwrap_err();
    assert_eq!(error.kind(), WorkKind::RootRefinement);
    assert_eq!(results, [UncertaintyReason::BudgetExhausted; 2]);
    assert_eq!(decided(refine_source_bounds(&source, 0)), source);
    assert_selects_root_of(&decided(refine_source_bounds(&source, 8)), &cbrt(2), CBRT2);
}

/// Check cumulative targets and compare zero-budget recovery with a fresh refinement.
#[test]
fn incremental_refinement_accumulates_steps_and_retries_after_no_progress() {
    let source = cbrt2();
    let mut refinement = decided(RepresentedRootRefinement::new(&source));
    assert_eq!(decided(refinement.refine_to(0)), &source);

    let first = decided(refinement.refine_to(8)).clone();
    assert_selects_root_of(&first, &cbrt(2), CBRT2);
    assert_ne!(first, source);
    // A target below the completed count performs no work.
    assert_eq!(decided(refinement.refine_to(4)), &first);
    let second = decided(refinement.refine_to(16)).clone();
    assert_selects_root_of(&second, &cbrt(2), CBRT2);
    let first_width = rational(&first.interval.upper) - rational(&first.interval.lower);
    let second_width = rational(&second.interval.upper) - rational(&second.interval.lower);
    assert!(second_width < first_width);

    // No budgeted progress keeps the completed count, so a later request retries.
    let mut blocked = decided(RepresentedRootRefinement::new(&source));
    let mut during = None;
    let outcome = work_budget::with_budget(WorkBudget::ZERO, || {
        during = Some(uncertain(blocked.refine_to(8)));
    });
    assert!(outcome.result.is_err());
    assert_eq!(during.unwrap(), UncertaintyReason::BudgetExhausted);
    assert_eq!(decided(blocked.refine_to(0)), &source);
    let retried = decided(blocked.refine_to(8)).clone();
    assert_eq!(retried, first);
    assert_selects_root_of(&retried, &cbrt(2), CBRT2);
}

/// Running out of work after two subdivisions preserves the last published
/// bracket. A fresh budget can finish the same target with its source identity.
#[test]
fn partial_budget_preserves_the_last_completed_refinement() {
    let mut source = cbrt2();
    source.constraint_index = 5;
    source.interval_index = 9;
    source.symbol = SymbolId(3);
    let mut refinement = decided(RepresentedRootRefinement::new(&source));
    let first = decided(refinement.refine_to(2)).clone();
    let outcome = work_budget::with_budget(
        WorkBudget {
            refinements: 2,
            promotions: 0,
        },
        || {
            assert_eq!(
                uncertain(refinement.refine_to(8)),
                UncertaintyReason::BudgetExhausted
            );
        },
    );
    assert_eq!(outcome.result.unwrap_err().kind(), WorkKind::RootRefinement);
    assert_eq!(outcome.usage.refinements, 2);
    assert_eq!(decided(refinement.refine_to(2)), &first);
    let finished = decided(refinement.refine_to(8));
    assert_eq!(
        finished,
        decided(decided(RepresentedRootRefinement::new(&source)).refine_to(8))
    );
    assert_selects_root_of(finished, &cbrt(2), CBRT2);
    assert_eq!(
        finished.polynomial_coefficients,
        source.polynomial_coefficients
    );
    assert_eq!(finished.constraint_index, 5);
    assert_eq!(finished.interval_index, 9);
    assert_eq!(finished.symbol, SymbolId(3));
    assert_eq!(
        represented_strict_sign(finished),
        Classification::Decided(RealSign::Positive)
    );
}

/// Exercise an exact midpoint, an included upper endpoint and a double root with
/// equal endpoint signs.
#[test]
fn incremental_refinement_finds_exact_dyadic_roots_and_handles_endpoint_roots() {
    // 4x^2 - 1 has the root 1/2, the first bisection midpoint of [0, 1].
    let half = root(&[-1, 0, 4], int(0), int(1));
    let mut refinement = decided(RepresentedRootRefinement::new(&half));
    let refined = decided(refinement.refine_to(4)).clone();
    assert_selects(&refined, &q(1, 2));
    assert_equal(refined.exact_point_witness().unwrap(), &q(1, 2));
    // Refining an exact point leaves it unchanged.
    assert_eq!(decided(refinement.refine_to(8)), &refined);

    // x - 2 on [1, 2] owns its root at the included upper endpoint, so the
    // endpoint signs are not opposite and the Sturm refinement is used.
    let endpoint = root(&[-2, 1], int(1), int(2));
    let mut refinement = decided(RepresentedRootRefinement::new(&endpoint));
    assert_selects(decided(refinement.refine_to(4)), &int(2));

    // (2x - 3)^2 has equal endpoint signs on [1, 2].
    let double = root(&[9, -12, 4], int(1), int(2));
    let mut refinement = decided(RepresentedRootRefinement::new(&double));
    let refined = decided(refinement.refine_to(4)).clone();
    assert_exact_zero(&Real::eval_poly(&refined.polynomial_coefficients, &q(3, 2)));
    assert_encloses(
        &RealInterval {
            lower: refined.interval.lower.clone(),
            upper: refined.interval.upper.clone(),
        },
        &q(3, 2),
    );
}

/// Certify rational interior samples even for symbolic endpoints separated by only
/// 2⁻²⁰.
#[test]
fn open_interval_scalars_lie_strictly_inside() {
    assert_equal(&scalar_in_open_interval(&int(1), &int(2)), &q(3, 2));
    for (lower, upper) in [
        (sqrt(2), sqrt(3)),
        (int(1), sqrt(2)),
        (sqrt(5), int(3)),
        (cbrt(2), sqrt(2)),
        // Endpoints 2^-20 apart need finer inner dyadic bounds.
        (sqrt(2), sqrt(2) + q(1, 1 << 20)),
    ] {
        let inside = scalar_in_open_interval(&lower, &upper);
        assert!(inside.exact_rational_normal_form().is_some());
        assert_strictly_between(&inside, &lower, &upper);
    }
}

// Dense tensor enclosures.

/// `x*y + 1` with an appended unit output axis.
fn xy_plus_one() -> DenseTensorPolynomial {
    tensor(&[2, 2, 1], ints(&[1, 0, 0, 1]))
}

/// Narrow the source intervals and check that the image still contains 1 + √6.
#[test]
fn dense_tensor_intervals_enclose_the_value_at_the_selected_tuple() {
    let sources = [sqrt2(), sqrt3()];
    let value = sqrt(6) + int(1);
    let interval = dense_image_interval(&xy_plus_one(), &sources, Default::default()).unwrap();
    assert_encloses(&interval, &value);

    // Enclosures follow the supplied isolators as they narrow.
    let refined = sources
        .iter()
        .map(|source| decided(refine_source_bounds(source, 24)))
        .collect::<Vec<_>>();
    let narrow = dense_image_interval(&xy_plus_one(), &refined, Default::default()).unwrap();
    assert_encloses(&narrow, &value);
    // sqrt(6) + 1 = 3.44948974...
    assert_strictly_between(&narrow.lower, &q(34494, 10000), &value);
    assert_strictly_between(&narrow.upper, &value, &q(34495, 10000));
}

/// Enclose irrational coefficients and the supplied point witnesses under dyadic
/// rounding.
#[test]
fn dense_tensor_intervals_round_coefficients_and_witnesses_outward() {
    let sources = [sqrt2()];
    // pi * x at sqrt(2).
    let polynomial = tensor(&[2, 1], vec![Real::zero(), Real::pi()]);
    let value = Real::pi() * sqrt(2);
    let rounded = dense_image_interval(
        &polynomial,
        &sources,
        DenseIntervalOptions {
            source_real_witnesses: None,
            coefficient_precision: Some(-40),
        },
    )
    .unwrap();
    assert_encloses(&rounded, &value);
    assert!(rounded.lower.exact_rational_normal_form().is_some());
    assert!(rounded.upper.exact_rational_normal_form().is_some());

    let witnesses = [Some(sqrt(2))];
    let point = dense_image_interval(
        &polynomial,
        &sources,
        DenseIntervalOptions {
            source_real_witnesses: Some(&witnesses),
            coefficient_precision: Some(-40),
        },
    )
    .unwrap();
    assert_encloses(&point, &value);
    // The witness replaces the [1, 2] isolator, so pi*sqrt(2) = 4.44288...
    // is bounded far more tightly than pi*[1, 2].
    assert_strictly_between(&point.lower, &q(4442, 1000), &value);
    assert_strictly_between(&point.upper, &value, &q(4443, 1000));

    let exact_witness = dense_image_interval(
        &xy_plus_one(),
        &[sqrt2(), sqrt3()],
        DenseIntervalOptions {
            source_real_witnesses: Some(&[Some(sqrt(2)), None]),
            coefficient_precision: None,
        },
    )
    .unwrap();
    // sqrt(2)*[1, 2] + 1.
    assert_equal(&exact_witness.lower, &(sqrt(2) + int(1)));
    assert_equal(&exact_witness.upper, &(int(2) * sqrt(2) + int(1)));
}

/// Reject incompatible source or output dimensions and retain zero terms during
/// coefficient rounding.
#[test]
fn dense_tensor_intervals_reject_mismatched_shapes_and_keep_stored_zeroes() {
    let sources = [sqrt2(), sqrt3()];
    // Missing output axis, wrong output degree, and too few sources.
    assert!(
        dense_image_interval(
            &tensor(&[2, 2], ints(&[1, 0, 0, 1])),
            &sources,
            Default::default()
        )
        .is_err()
    );
    assert!(
        dense_image_interval(
            &tensor(&[2, 2, 2], ints(&[0; 8])),
            &sources,
            Default::default()
        )
        .is_err()
    );
    assert!(dense_image_interval(&xy_plus_one(), &sources[..1], Default::default()).is_err());
    assert!(
        dense_image_interval(
            &xy_plus_one(),
            &sources,
            DenseIntervalOptions {
                source_real_witnesses: Some(&[None]),
                coefficient_precision: None
            }
        )
        .is_err()
    );

    let zero = dense_image_interval(
        &tensor(&[2, 2, 1], ints(&[0; 4])),
        &sources,
        Default::default(),
    )
    .unwrap();
    assert_exact_zero(&zero.lower);
    assert_exact_zero(&zero.upper);

    // A zero coefficient beside a nonzero one under coefficient rounding.
    let sparse = tensor(&[2, 2, 1], ints(&[0, 0, 0, 3]));
    let interval = dense_image_interval(
        &sparse,
        &sources,
        DenseIntervalOptions {
            source_real_witnesses: None,
            coefficient_precision: Some(-32),
        },
    )
    .unwrap();
    assert_encloses(&interval, &(int(3) * sqrt(6)));
}

/// Check scalar and image shapes on the empty tuple, then bound x² − 3 at √2.
#[test]
fn dense_polynomial_value_intervals_require_one_axis_per_source() {
    let scalar = tensor(&[], ints(&[7]));
    let image = tensor(&[1], ints(&[7]));
    for range in [
        dense_polynomial_interval(&scalar, &[], Default::default()),
        dense_polynomial_interval(
            &scalar,
            &[],
            DenseIntervalOptions {
                source_real_witnesses: None,
                coefficient_precision: Some(-32),
            },
        ),
        dense_image_interval(&image, &[], Default::default()),
    ] {
        let range = range.unwrap();
        assert_eq!(range.lower, int(7));
        assert_eq!(range.upper, int(7));
    }
    assert!(dense_image_interval(&scalar, &[], Default::default()).is_err());
    assert!(dense_polynomial_interval(&image, &[], Default::default()).is_err());

    let sources = [sqrt2()];
    // x^2 - 3 at sqrt(2) is -1.
    let polynomial = tensor(&[3], ints(&[-3, 0, 1]));
    let interval = dense_polynomial_interval(&polynomial, &sources, Default::default()).unwrap();
    assert_encloses(&interval, &int(-1));
    let rounded = dense_polynomial_interval(
        &polynomial,
        &sources,
        DenseIntervalOptions {
            source_real_witnesses: None,
            coefficient_precision: Some(-32),
        },
    )
    .unwrap();
    assert_encloses(&rounded, &int(-1));
    assert!(
        dense_polynomial_interval(
            &tensor(&[3, 1], ints(&[-3, 0, 1])),
            &sources,
            Default::default()
        )
        .is_err()
    );
}

/// Enclose √2 + √3 on the positive sheet and decline a negative radicand.
#[test]
fn positive_square_root_intervals_enclose_the_authored_sheet() {
    let sources = [sqrt2()];
    let x = on_axis(1, 0, ints(&[0, 1]));
    // x + sqrt(3) at sqrt(2).
    let interval = dense_positive_square_root_interval(
        &x,
        &constant(1, int(1)),
        &constant(1, int(3)),
        &sources,
        Default::default(),
    )
    .unwrap();
    assert_encloses(&interval, &(sqrt(2) + sqrt(3)));
    // A negative radicand has no real square root.
    assert!(
        dense_positive_square_root_interval(
            &x,
            &constant(1, int(1)),
            &constant(1, int(-1)),
            &sources,
            Default::default()
        )
        .is_err()
    );
}

/// Enclose the mixed radical term at √2, including with rounded witnesses, and reject
/// a negative radicand.
#[test]
fn two_square_root_intervals_enclose_every_radical_term() {
    let sources = [sqrt2()];
    let x = on_axis(1, 0, ints(&[0, 1]));
    let x_squared = on_axis(1, 0, ints(&[0, 0, 1]));
    // 1 + x*sqrt(3) + 0*sqrt(x^2) + 1*sqrt(3)*sqrt(x^2) = 1 + 2*sqrt(6).
    let expression = radical_expression::TwoSquareRootExpression {
        rational: constant(1, int(1)),
        first: x.clone(),
        second: constant(1, Real::zero()),
        product: constant(1, int(1)),
    };
    let value = int(1) + int(2) * sqrt(6);
    let interval = dense_two_positive_square_root_interval(
        &expression,
        &constant(1, int(3)),
        &x_squared,
        &sources,
        Default::default(),
    )
    .unwrap();
    assert_encloses(&interval, &value);

    let refined = [decided(refine_source_bounds(&sources[0], 20))];
    let witnesses = [None];
    let rounded = dense_two_positive_square_root_interval(
        &expression,
        &constant(1, int(3)),
        &x_squared,
        &refined,
        DenseIntervalOptions {
            source_real_witnesses: Some(&witnesses),
            coefficient_precision: Some(-48),
        },
    )
    .unwrap();
    assert_encloses(&rounded, &value);
    // 1 + 2*sqrt(6) = 5.89897948...
    assert_strictly_between(&rounded.lower, &q(5898, 1000), &value);
    assert_strictly_between(&rounded.upper, &value, &q(5899, 1000));

    assert!(
        dense_two_positive_square_root_interval(
            &expression,
            &constant(1, int(-3)),
            &x_squared,
            &sources,
            Default::default()
        )
        .is_err()
    );
}

/// Stored-zero terms may skip arithmetic only after their axes and both generator
/// shapes have been matched to the selected tuple.
#[test]
fn two_radical_bounds_reject_wrong_rank_in_inactive_terms_and_generators() {
    let one = constant(1, int(1));
    let zero = constant(1, int(0));
    let wrong = constant(2, int(0));
    for index in 0..5 {
        let mut parts = [&zero, &zero, &zero, &one, &one];
        parts[index] = &wrong;
        let [first, second, product, a, b] = parts;
        let expression = radical_expression::TwoSquareRootExpression {
            rational: one.clone(),
            first: first.clone(),
            second: second.clone(),
            product: product.clone(),
        };
        assert!(
            dense_two_positive_square_root_interval(
                &expression,
                a,
                b,
                &[sqrt2()],
                Default::default()
            )
            .is_err(),
            "inactive input {index}"
        );
    }
}

/// Check a nested image interval against an independently constructed sum.
#[test]
fn nested_intervals_combine_the_retained_and_radical_parts() {
    let sources = [sqrt3()];
    let radical = sqrt2();
    let retained = tensor(&[2, 1], ints(&[0, 1]));
    let candidate = tensor(&[1, 1], ints(&[1]));
    let interval =
        represented_tensor_nested_interval(&retained, &candidate, &sources, &radical).unwrap();
    assert_encloses(&interval, &(sqrt(3) + sqrt(2)));
    assert!(
        represented_tensor_nested_interval(
            &tensor(&[2], ints(&[0, 1])),
            &candidate,
            &sources,
            &radical
        )
        .is_err()
    );
}

/// An invalid radical selection cannot supply an interval even when its multiplier vanishes.
#[test]
fn nested_intervals_reject_stale_and_nonunit_radical_evidence() {
    let mut stale = sqrt2();
    stale.interval.exact_root = Some(int(1));
    for invalid in [stale, non_unit_root()] {
        for multiplier in [0, 1] {
            assert!(
                represented_tensor_nested_interval(
                    &constant(1, int(2)),
                    &constant(1, int(multiplier)),
                    &[],
                    &invalid
                )
                .is_err()
            );
        }
    }
}

// Orders, signs and equality.

/// Compare selected conjugates and different equations for the same scalar under
/// strict predicates.
#[test]
fn strict_orders_and_equality_follow_the_selected_values() {
    let (s2, s3) = (sqrt2(), sqrt3());
    assert_eq!(
        represented_order(&s2, &s3),
        Classification::Decided(Ordering::Less)
    );
    assert_eq!(
        represented_order(&s3, &s2),
        Classification::Decided(Ordering::Greater)
    );
    assert_eq!(
        represented_order(&s2, &s2),
        Classification::Decided(Ordering::Equal)
    );
    assert_eq!(
        represented_order(&s2, &exact(&sqrt(2))),
        Classification::Decided(Ordering::Equal)
    );
    assert_eq!(
        represented_order(&cbrt2(), &exact(&q(5, 4))),
        Classification::Decided(Ordering::Greater)
    );

    assert_eq!(
        represented_order(&s2, &sqrt2_from_cubic()),
        Classification::Decided(std::cmp::Ordering::Equal)
    );
    assert_eq!(
        represented_order(&s2, &exact(&sqrt(2))),
        Classification::Decided(std::cmp::Ordering::Equal)
    );
    assert_eq!(
        represented_order(&s2, &s3).map(Ordering::is_eq),
        Classification::Decided(false)
    );
    assert_eq!(
        represented_order(&s2, &negative_sqrt2()),
        Classification::Decided(Ordering::Greater)
    );
}

/// Check strict signs even when both isolators straddle zero.
#[test]
fn strict_signs_use_the_isolator_then_a_certified_comparison() {
    assert_eq!(
        represented_strict_sign(&cbrt2()),
        Classification::Decided(RealSign::Positive)
    );
    assert_eq!(
        represented_strict_sign(&negative_sqrt2()),
        Classification::Decided(RealSign::Negative)
    );
    assert_eq!(
        represented_strict_sign(&exact(&Real::zero())),
        Classification::Decided(RealSign::Zero)
    );
    // x^3 + x - 1 and x^3 + x + 1 are increasing; their roots are about
    // +0.6823 and -0.6823, inside isolators that straddle zero.
    assert_eq!(
        represented_strict_sign(&root(&[-1, 1, 0, 1], int(-1), int(1))),
        Classification::Decided(RealSign::Positive)
    );
    assert_eq!(
        represented_strict_sign(&root(&[1, 1, 0, 1], int(-1), int(1))),
        Classification::Decided(RealSign::Negative)
    );
}

/// Bounds moved away from a retained point cannot certify its opposite sign,
/// even when the cached validation status predates the edit.
#[test]
fn strict_sign_rejects_stale_point_bounds() {
    for (point, lower, upper) in [(-1, 1, 2), (1, -2, -1)] {
        let mut source = exact(&int(point));
        source.interval.lower = int(lower);
        source.interval.upper = int(upper);
        assert!(source.is_valid());
        assert_eq!(
            represented_strict_sign(&source),
            Classification::Uncertain(UncertaintyReason::Predicate)
        );
    }
}

/// Preserve uncertainty when a trigonometric identity has no strict zero proof.
#[test]
fn undecidable_exact_zeroes_have_no_strict_order_or_sign() {
    let value = exact(&unknown_zero());
    assert_eq!(
        represented_order(&value, &exact(&Real::zero())),
        Classification::Uncertain(UncertaintyReason::Ordering)
    );
    assert_eq!(
        represented_order(&value, &exact(&Real::zero())).map(Ordering::is_eq),
        Classification::Uncertain(UncertaintyReason::Ordering)
    );
    assert_eq!(
        represented_strict_sign(&value),
        Classification::Uncertain(UncertaintyReason::Predicate)
    );
    assert_eq!(
        represented_order(&exact(&Real::zero()), &value).map(Ordering::is_eq),
        Classification::Uncertain(UncertaintyReason::Ordering)
    );
}

/// A cached point with a different live equation cannot contribute either a
/// translated scalar or an identity image. Invalid repeated axes cannot cancel.
#[test]
fn affine_replay_rejects_stale_points_and_identity_images() {
    let mut stale = exact(&int(3));
    stale.polynomial_coefficients[0] = int(-4);
    for (source, scale, offset) in [(&stale, 2, 1), (&non_unit_root(), 1, 0), (&stale, 0, 1)] {
        assert_eq!(
            uncertain(represented_affine_coordinate(
                &[(source, &int(scale))],
                &int(offset)
            )),
            UncertaintyReason::Unsupported
        );
    }
    for policy in [
        Mode::Strict,
        Mode::Approximate,
        Mode::StrictPassOfApproximate,
    ] {
        let policy = Policy::new(policy);
        assert_eq!(
            represented_order_to_real(&stale, &int(3), &policy),
            Classification::Uncertain(UncertaintyReason::Unsupported)
        );
        assert_eq!(policy.observed.get(), 0);
    }
    stale.interval.exact_root = None;
    let mut stale_surd = point_isolator(&[-2, 0, 1], sqrt(2));
    stale_surd.polynomial_coefficients[0] = int(-3);
    for bare in [&stale, &stale_surd] {
        assert!(!bare.has_valid_local_evidence());
        assert_eq!(
            validate_algebraic_root_representation(bare, PredicatePolicy::STRICT).status,
            AlgebraicRootValidationStatus::WitnessDoesNotSatisfyPolynomial
        );
        assert_eq!(
            uncertain(represented_affine_coordinate(&[(bare, &int(0))], &int(1))),
            UncertaintyReason::Unsupported
        );
    }
    let invalid = non_unit_root();
    assert_eq!(
        uncertain(represented_affine_coordinate(
            &[(&invalid, &int(1)), (&invalid, &int(-1))],
            &int(5)
        )),
        UncertaintyReason::Unsupported
    );
}

/// Tensor constants and repeated axes both depend on the original selections.
#[test]
fn affine_replay_checks_sources_before_tensor_substitution() {
    let mut stale = exact(&int(3));
    stale.interval.exact_root = Some(int(4));
    for source in [stale, non_unit_root()] {
        let pair = [source.clone(), source];
        assert!(represented_tensor_coordinates(&pair).is_uncertain());
        assert_eq!(
            represented_tensor_coordinates(&pair),
            Classification::Uncertain(UncertaintyReason::Unsupported)
        );
        assert!(
            dense_substitute_affinely_related_sources(tensor(&[2, 2], ints(&[0, -1, 1, 0])), &pair)
                .is_err()
        );
    }
}

/// Both exact-vector and mixed-vector paths must replay the components
/// before using a stored point as a coefficient.
#[test]
fn affine_replay_checks_vector_coefficients_in_both_orders() {
    let mut stale = exact(&int(3));
    stale.interval.upper = int(2);
    let vector = [stale, exact(&int(2))];
    for other in [[exact(&int(1)), exact(&int(0))], [sqrt2(), sqrt3()]] {
        for (a, b) in [(&vector, &other), (&other, &vector)] {
            assert_eq!(
                uncertain(represented_vector_dot_cross(a, b)),
                UncertaintyReason::Unsupported
            );
        }
    }
}

/// Both vector products need the independent √2 and ∛2 coordinates.
/// Denying promotion preserves the resource reason, and retry proves the dot product.
#[test]
fn affine_replay_preserves_vector_resource_failures() {
    let first = [sqrt2(), cbrt2()];
    let second = [exact(&int(1)), exact(&int(1))];
    let mut attempt = None;
    let denied = work_budget::with_budget(WorkBudget::ZERO, || {
        attempt = Some(represented_vector_dot_cross(&first, &second));
    });
    assert_eq!(
        denied.result.unwrap_err().kind(),
        WorkKind::AlgebraicPromotion
    );
    assert_eq!(
        attempt.unwrap(),
        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
    );
    let [dot, cross] = decided(represented_vector_dot_cross(&first, &second));
    assert_selects_root_of(&dot, &(sqrt(2) + cbrt(2)), &[-4, -24, 12, -4, -6, 0, 1]);
    assert_selects_root_of(&cross, &(sqrt(2) - cbrt(2)), &[-4, 24, 12, 4, -6, 0, 1]);
}

/// Equal or reflected bounds do not establish a unit relation for stale evidence.
#[test]
fn affine_replay_checks_both_operands_before_reporting_unit_scales() {
    let mut stale = exact(&int(3));
    stale.polynomial_coefficients[0] = int(-4);
    for (a, b) in [
        (&stale, &exact(&int(-3))),
        (&exact(&int(3)), &stale),
        (&non_unit_root(), &non_unit_root()),
    ] {
        assert_eq!(
            represented_zero_offset_unit_scales(a, b),
            Classification::Uncertain(UncertaintyReason::Unsupported)
        );
    }
}

/// The roots of x(x−1) in (0,1] and x(x+1) in (−1,0] are one and zero.
/// Reflection exchanges numeric endpoints and reverses their ownership.
#[test]
fn affine_replay_reflection_preserves_partition_ownership() {
    let one = root(&[0, -1, 1], int(0), int(1));
    let zero = root(&[0, 1, 1], int(-1), int(0));
    for (a, b) in [(&one, &zero), (&zero, &one)] {
        assert_eq!(decided(represented_zero_offset_unit_scales(a, b)), 0);
    }
    let negative_one = root(&[0, 1, 1], int(-2), int(-1));
    assert_eq!(
        decided(represented_zero_offset_unit_scales(&one, &negative_one)),
        NEGATIVE_UNIT_SCALE
    );
}

/// A zero selected by a proper asymmetric interval admits both unit scales,
/// including when the other zero has a different polynomial or a point witness.
#[test]
fn affine_replay_zero_unit_scales_preserve_axial_ambiguity() {
    let zero = root(&[0, 1], int(-1), int(2));
    for other in [
        zero.clone(),
        root(&[0, 1, 1], int(-1), int(0)),
        exact(&int(0)),
    ] {
        for (a, b) in [(&zero, &other), (&other, &zero)] {
            assert_eq!(
                decided(represented_zero_offset_unit_scales(a, b)),
                POSITIVE_UNIT_SCALE | NEGATIVE_UNIT_SCALE
            );
        }
    }
}

/// Optional point substitutions must share the source equation and the
/// owned root. A conjugate, an excluded endpoint and an interior nonroot
/// each give a false singleton bound for the identity polynomial.
#[test]
fn affine_replay_tensor_witnesses_must_select_the_source() {
    let identity = tensor(&[2, 1], ints(&[0, 1]));
    for (source, candidate) in [
        (sqrt2(), -sqrt(2)),
        (sqrt2(), q(3, 2)),
        (root(&[0, -1, 1], int(0), int(1)), int(0)),
        (exact(&int(1)), int(2)),
    ] {
        for precision in [None, Some(-32)] {
            assert!(
                dense_image_interval(
                    &identity,
                    std::slice::from_ref(&source),
                    DenseIntervalOptions {
                        source_real_witnesses: Some(&[Some(candidate.clone())]),
                        coefficient_precision: precision
                    }
                )
                .is_err()
            );
        }
    }
    let irrational = sqrt2();
    let unresolved = sqrt(2) + unknown_zero();
    let fallback = dense_image_interval(
        &identity,
        std::slice::from_ref(&irrational),
        DenseIntervalOptions {
            source_real_witnesses: Some(&[Some(unresolved)]),
            coefficient_precision: None,
        },
    )
    .unwrap();
    assert_eq!(fallback.lower, irrational.interval.lower);
    assert_eq!(fallback.upper, irrational.interval.upper);
    let selected = root(&[0, -1, 1], int(0), int(1));
    let interval = dense_image_interval(
        &identity,
        &[selected],
        DenseIntervalOptions {
            source_real_witnesses: Some(&[Some(int(1))]),
            coefficient_precision: None,
        },
    )
    .unwrap();
    assert_equal(&interval.lower, &int(1));
    assert_equal(&interval.upper, &int(1));
}

/// A stale point box cannot prove a tensor sign, including on an approximate
/// pass. No approximation receipt can turn an invalid selection into input.
#[test]
fn affine_replay_tensor_refinement_rejects_moved_point_bounds() {
    let mut source = exact(&int(-1));
    source.interval.lower = int(1);
    source.interval.upper = int(2);
    let polynomial = on_axis(1, 0, ints(&[0, 1]));
    let value = tensor(&[2, 1], ints(&[0, 1]));
    assert!(
        dense_image_interval(&value, std::slice::from_ref(&source), Default::default()).is_err()
    );
    let zero_tensor = tensor(&[1, 1], vec![int(0)]);
    assert!(
        dense_image_interval(
            &zero_tensor,
            std::slice::from_ref(&source),
            Default::default()
        )
        .is_err()
    );
    assert_eq!(
        represented_tensor_ratio(
            &zero_tensor,
            &tensor(&[1, 1], vec![int(1)]),
            std::slice::from_ref(&source)
        ),
        Classification::Uncertain(UncertaintyReason::Unsupported)
    );
    for mode in [
        Mode::Strict,
        Mode::Approximate,
        Mode::StrictPassOfApproximate,
    ] {
        let policy = Policy::new(mode);
        assert_eq!(
            dense_tuple_sign_by_refinement(
                &polynomial,
                &value,
                std::slice::from_ref(&source),
                &policy
            ),
            Classification::Uncertain(UncertaintyReason::Unsupported)
        );
        assert_eq!(policy.observed.get(), 0);
    }
}

/// Check the ±1 scale masks across points, proportional equations, reflected roots
/// and independent selections.
#[test]
fn unit_scales_certify_identity_and_reflection() {
    let both = POSITIVE_UNIT_SCALE | NEGATIVE_UNIT_SCALE;
    // Exact witnesses.
    assert_eq!(
        decided(represented_zero_offset_unit_scales(
            &exact(&int(2)),
            &exact(&int(2))
        )),
        POSITIVE_UNIT_SCALE
    );
    assert_eq!(
        decided(represented_zero_offset_unit_scales(
            &exact(&int(2)),
            &exact(&int(-2))
        )),
        NEGATIVE_UNIT_SCALE
    );
    assert_eq!(
        decided(represented_zero_offset_unit_scales(
            &exact(&Real::zero()),
            &exact(&Real::zero())
        )),
        both
    );
    assert_eq!(
        decided(represented_zero_offset_unit_scales(
            &exact(&int(2)),
            &exact(&int(3))
        )),
        0
    );

    // Structural identity, proportional polynomials and reflections.
    let s2 = sqrt2();
    assert_eq!(
        decided(represented_zero_offset_unit_scales(&s2, &s2)),
        POSITIVE_UNIT_SCALE
    );
    assert_eq!(
        decided(represented_zero_offset_unit_scales(
            &s2,
            &root(&[-4, 0, 2], int(1), int(2))
        )),
        POSITIVE_UNIT_SCALE
    );
    assert_eq!(
        decided(represented_zero_offset_unit_scales(&s2, &negative_sqrt2())),
        NEGATIVE_UNIT_SCALE
    );
    // x^3 + 2 on [-2, -1] selects -cbrt(2); odd powers change sign.
    assert_eq!(
        decided(represented_zero_offset_unit_scales(
            &cbrt2(),
            &root(&[2, 0, 0, 1], int(-2), int(-1))
        )),
        NEGATIVE_UNIT_SCALE
    );

    // Different defining polynomials require a certified equality proof.
    assert_eq!(
        decided(represented_zero_offset_unit_scales(
            &s2,
            &sqrt2_from_cubic()
        )),
        POSITIVE_UNIT_SCALE
    );
    assert_eq!(
        decided(represented_zero_offset_unit_scales(
            &s2,
            &root(&[6, -2, -3, 1], int(-2), int(-1))
        )),
        NEGATIVE_UNIT_SCALE
    );
    assert_eq!(
        decided(represented_zero_offset_unit_scales(
            &s2,
            &root(&[-2, 0, 1], int(1), q(3, 2))
        )),
        POSITIVE_UNIT_SCALE
    );
    assert_eq!(
        decided(represented_zero_offset_unit_scales(&s2, &sqrt3())),
        0
    );
    assert_eq!(
        decided(represented_zero_offset_unit_scales(&exact(&sqrt(2)), &s2)),
        POSITIVE_UNIT_SCALE
    );
}

// Affine images.

/// Independent quarter turns of (2,3) verify sign, axis order and the
/// absence of a normalization prerequisite. A reflection or dilation
/// must not produce a certificate.
#[test]
fn planar_quarter_turns_preserve_orientation() {
    let pair = |x, y| [exact(&int(x)), exact(&int(y))];
    let a = pair(2, 3);
    for (b, expected) in [
        (pair(2, 3), Some(QuarterTurns::Zero)),
        (pair(-3, 2), Some(QuarterTurns::One)),
        (pair(-2, -3), Some(QuarterTurns::Two)),
        (pair(3, -2), Some(QuarterTurns::Three)),
        (pair(3, 2), None),
        (pair(4, 6), None),
    ] {
        assert_eq!(
            represented_quarter_turns(&a, &b),
            Classification::Decided(expected)
        );
    }
    let zero = pair(0, 0);
    assert_eq!(
        represented_quarter_turns(&zero, &zero),
        Classification::Decided(Some(QuarterTurns::Zero))
    );
    for axis in 0..2 {
        let mut stale = a.clone();
        stale[axis].polynomial_coefficients[0] = int(0);
        for (left, right) in [(&a, &stale), (&stale, &a)] {
            assert_eq!(
                represented_quarter_turns(left, right),
                Classification::Uncertain(UncertaintyReason::Unsupported)
            );
        }
    }
}

/// A zero refinement budget stops the repeated-root comparison before
/// an alternative sign or order proof, including in the approximate pass.
#[test]
fn selected_sign_and_order_respect_refinement_denial() {
    let value = root(&[4, 0, 0, -4, 0, 0, 1], int(-1), int(2));
    let policy = Policy::new(Mode::Approximate);
    for scalar_order in [false, true] {
        let run = || {
            if scalar_order {
                represented_order_to_real(&value, &int(1), &policy).map(|o| o == Ordering::Greater)
            } else {
                represented_policy_sign(&value, &policy).map(|s| s == RealSign::Positive)
            }
        };
        let result = work_budget::with_budget(
            WorkBudget {
                refinements: 0,
                promotions: usize::MAX,
            },
            || {
                assert_eq!(
                    run(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            },
        );
        assert_eq!(result.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(result.usage.refinements, 0);
        assert_eq!(run(), Classification::Decided(true));
        assert_eq!(policy.observed.get(), 0);
    }
}

/// Check exact affine point witnesses, including empty and zero-coefficient sums.
#[test]
fn affine_images_of_exact_points_stay_exact() {
    let two = exact(&int(2));
    let radical = exact(&sqrt(2));
    let image = decided(represented_affine_coordinate(
        &[(&two, &int(3)), (&radical, &int(1))],
        &int(1),
    ));
    assert_equal(image.exact_point_witness().unwrap(), &(int(7) + sqrt(2)));

    // A zero scale removes the term entirely; no terms leave the offset.
    let image = decided(represented_affine_coordinate(
        &[(&sqrt3(), &Real::zero())],
        &int(5),
    ));
    assert_equal(image.exact_point_witness().unwrap(), &int(5));
    let image = decided(represented_affine_coordinate(&[], &sqrt(2)));
    assert_equal(image.exact_point_witness().unwrap(), &sqrt(2));
}

/// Check scaling, translation and reflection against the image of a single selected
/// root.
#[test]
fn affine_images_of_one_selected_root() {
    let s2 = sqrt2();
    assert_eq!(
        decided(represented_affine_coordinate(
            &[(&s2, &int(1))],
            &Real::zero()
        )),
        s2
    );
    let image = decided(represented_affine_coordinate(&[(&s2, &int(2))], &int(1)));
    assert_selects(&image, &(int(2) * sqrt(2) + int(1)));
    let image = decided(represented_affine_coordinate(
        &[(&s2, &int(-1))],
        &Real::zero(),
    ));
    assert_selects(&image, &-sqrt(2));
    let image = decided(represented_affine_coordinate(
        &[(&cbrt2(), &q(-1, 3))],
        &int(2),
    ));
    // x = 2 - c/3 with c^3 = 2: 27(2 - x)^3 = 2.
    assert_selects_root_of(
        &image,
        &(int(2) - cbrt(2) * q(1, 3)),
        &[214, -324, 162, -27],
    );
}

/// Cancel equal or reflected selections and check the resulting scalar.
#[test]
fn affine_images_collapse_related_sources() {
    let s2 = sqrt2();
    let image = decided(represented_affine_coordinate(
        &[(&s2, &int(1)), (&s2, &int(1))],
        &Real::zero(),
    ));
    assert_selects(&image, &(int(2) * sqrt(2)));

    // sqrt(2) - sqrt(2) + 5 cancels to an exact point.
    let image = decided(represented_affine_coordinate(
        &[(&s2, &int(1)), (&s2, &int(-1))],
        &int(5),
    ));
    assert_equal(image.exact_point_witness().unwrap(), &int(5));

    // sqrt(2) + (-sqrt(2)) through a certified affine relation.
    let image = decided(represented_affine_coordinate(
        &[(&s2, &int(1)), (&negative_sqrt2(), &int(1))],
        &int(1),
    ));
    assert_selects(&image, &int(1));

    let image = decided(represented_affine_coordinate(
        &[(&s2, &int(1)), (&sqrt3(), &int(1))],
        &Real::zero(),
    ));
    assert_selects(&image, &(sqrt(2) + sqrt(3)));
}

/// Verify images of √2 and ∛2 against hand-derived elimination equations.
#[test]
fn affine_images_of_independent_sources_use_a_tensor_image() {
    let image = decided(represented_affine_coordinate(
        &[(&sqrt2(), &int(1)), (&cbrt2(), &int(1))],
        &Real::zero(),
    ));
    // With a^2 = 2 and (x - a)^3 = 2: (x^3 + 6x - 2)^2 = 2(3x^2 + 2)^2.
    assert_selects_root_of(&image, &(sqrt(2) + cbrt(2)), &[-4, -24, 12, -4, -6, 0, 1]);

    // (a - x)^3 = 2: (x^3 + 6x + 2)^2 = 2(3x^2 + 2)^2.
    let image = decided(represented_affine_coordinate(
        &[(&sqrt2(), &int(1)), (&cbrt2(), &int(-1))],
        &Real::zero(),
    ));
    assert_selects_root_of(&image, &(sqrt(2) - cbrt(2)), &[-4, 24, 12, 4, -6, 0, 1]);

    // (x - 2a)^3 = 2: (x^3 + 24x - 2)^2 = 2(6x^2 + 16)^2.
    let image = decided(represented_affine_coordinate(
        &[(&sqrt2(), &int(2)), (&cbrt2(), &int(1))],
        &Real::zero(),
    ));
    assert_selects_root_of(
        &image,
        &(int(2) * sqrt(2) + cbrt(2)),
        &[-508, -96, 192, -4, -24, 0, 1],
    );
}

/// Distinguish an undecidable coefficient from a source with a non-unit root count.
#[test]
fn affine_images_report_undecided_scales_and_invalid_sources() {
    // The scale is exactly zero but not provably so.
    assert_eq!(
        uncertain(represented_affine_coordinate(
            &[(&sqrt2(), &unknown_zero())],
            &Real::zero()
        )),
        UncertaintyReason::Predicate
    );
    assert_eq!(
        uncertain(represented_affine_coordinate(
            &[(&non_unit_root(), &int(2))],
            &Real::zero()
        )),
        UncertaintyReason::Unsupported
    );
}

/// Require typed work exhaustion for independent-root images and further calls in the
/// exhausted scope.
#[test]
fn exhausted_budgets_stop_tensor_images_before_publication() {
    let (s2, c2) = (sqrt2(), cbrt2());
    let mut first = None;
    let mut after = None;
    let outcome = work_budget::with_budget(WorkBudget::ZERO, || {
        first = Some(represented_affine_coordinate(
            &[(&s2, &int(1)), (&c2, &int(1))],
            &Real::zero(),
        ));
        // The scope is now exhausted; a new construction stops immediately.
        after = Some(represented_affine_coordinate(
            &[(&s2, &int(1)), (&c2, &int(-1))],
            &Real::zero(),
        ));
    });
    assert_eq!(
        outcome.result.unwrap_err().kind(),
        WorkKind::AlgebraicPromotion
    );
    assert_eq!(
        first.unwrap(),
        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
    );
    assert_eq!(
        after.unwrap(),
        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
    );

    let mut ratio = None;
    let mut value = None;
    let outcome = work_budget::with_budget(WorkBudget::ZERO, || {
        ratio = Some(represented_ratio(&c2, &s2));
        value = Some(represented_dense_value_refined(
            &tensor(&[2, 2, 1], ints(&[0, 1, 1, 0])),
            &[s2.clone(), c2.clone()],
        ));
    });
    assert!(outcome.result.is_err());
    assert_eq!(
        ratio.unwrap(),
        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
    );
    assert_eq!(
        value.unwrap(),
        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
    );
}

// Ratios.

/// Check a quadratic quotient, a unit quotient and the sixth-root image of ∛2 / √2.
#[test]
fn ratios_of_selected_roots() {
    let image = decided(represented_ratio(&sqrt2(), &sqrt3()));
    assert_selects(&image, &(sqrt(2) / sqrt(3)).unwrap());
    let image = decided(represented_ratio(&sqrt2(), &sqrt2()));
    assert_selects(&image, &int(1));
    let image = decided(represented_ratio(&cbrt2(), &sqrt2()));
    // cbrt(2)/sqrt(2) = 2^(-1/6): 2x^6 = 1.
    assert_selects_root_of(
        &image,
        &(cbrt(2) / sqrt(2)).unwrap(),
        &[-1, 0, 0, 0, 0, 0, 2],
    );
    let image = decided(represented_ratio(&exact(&Real::zero()), &sqrt2()));
    assert_selects(&image, &Real::zero());
}

/// Keep the direct ratio undecided while its denominator box spans zero.
#[test]
fn ratios_with_a_denominator_isolator_containing_zero_are_undecided() {
    // The denominator root is about 0.6823, but its isolator [-1, 1]
    // contains zero, so no quotient enclosure exists.
    let denominator = root(&[-1, 1, 0, 1], int(-1), int(1));
    assert_eq!(
        uncertain(represented_ratio(&sqrt2(), &denominator)),
        UncertaintyReason::Predicate
    );
}

// Dense values.

/// An explicit selected √2 inside a wider isolator fixes the active axis.
/// A proposed external witness must still agree with the selected root.
#[test]
fn dense_tensor_enclosures_use_the_replayed_source_point() {
    let mut source = sqrt2();
    let value = sqrt(2);
    source.interval.exact_root = Some(value.clone());
    assert!(source.has_valid_local_evidence());
    let identity = tensor(&[2, 1], ints(&[0, 1]));
    let sources = std::slice::from_ref(&source);
    let bounds = dense_image_interval(&identity, sources, Default::default()).unwrap();
    assert_equal(&bounds.lower, &value);
    assert_equal(&bounds.upper, &value);
    assert!(
        dense_image_interval(
            &identity,
            sources,
            DenseIntervalOptions {
                source_real_witnesses: Some(&[Some(-value)]),
                coefficient_precision: None
            }
        )
        .is_err()
    );
}

/// At x=±√2 the conjugate images z=x²+εx satisfy (z−2)²=2ε².
/// The 64-bit box contains both roots. More dyadic precision, with no
/// further subdivision of x, determines the selected side of 2.
#[test]
fn dense_tensor_refinement_separates_close_images_of_an_exact_source_point() {
    for (mut source, point, exponent) in
        [(sqrt2(), sqrt(2), 100), (negative_sqrt2(), -sqrt(2), 180)]
    {
        source.interval.lower = point.clone();
        source.interval.upper = point.clone();
        source.interval.exact_root = Some(point.clone());
        assert!(source.has_valid_local_evidence());
        let epsilon = int(2).powi_i64(-exponent).unwrap();
        let image = tensor(&[3, 1], vec![int(0), epsilon.clone(), int(1)]);
        let sources = std::slice::from_ref(&source);
        assert_eq!(
            uncertain(represented_dense_value_with_coefficient_precision(
                &image, sources, -64
            )),
            UncertaintyReason::Predicate
        );
        let expected = int(2) + &epsilon * &point;
        let constant = int(4) - int(2) * &epsilon * &epsilon;
        let coefficients = [rational(&constant), rational(&int(-4)), rational(&int(1))];
        let fine = decided(represented_dense_value_with_coefficient_precision(
            &image, sources, -256,
        ));
        assert_selects_root_of_rationals(&fine, &expected, &coefficients);
        let denied = work_budget::with_budget(WorkBudget::ZERO, || {
            assert_eq!(
                uncertain(represented_dense_value_refined(&image, sources)),
                UncertaintyReason::BudgetExhausted
            );
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        let refined = decided(represented_dense_value_refined(&image, sources));
        assert_selects_root_of_rationals(&refined, &expected, &coefficients);
    }
}

/// At the selected upper endpoint x=1 the image 1−x² is zero. Its initial
/// closed enclosure `[0,1]` also contains the image 7/16 of the foreign root −3/4.
#[test]
fn tensor_image_closed_enclosure_keeps_the_selected_endpoint() {
    let source = root(&[-3, -1, 4], int(0), int(1));
    let image = tensor(&[3, 1], ints(&[1, 0, -1]));
    let sources = std::slice::from_ref(&source);
    match represented_dense_value_with_coefficient_precision(&image, sources, -64) {
        Classification::Decided(value) => assert_selects(&value, &int(0)),
        Classification::Uncertain(reason) => assert_eq!(reason, UncertaintyReason::Predicate),
    }
    let refined = decided(represented_dense_value_refined(&image, sources));
    assert_selects(&refined, &int(0));

    // With conjugate 3, the other image of 5−x² is −4, outside [4,5].
    // The lower root 4 is unique and is outside the cardinal shortcuts.
    let source = root(&[3, -4, 1], int(0), int(1));
    let unique = tensor(&[3, 1], ints(&[5, 0, -1]));
    let value = decided(represented_dense_value_with_coefficient_precision(
        &unique,
        &[source],
        -64,
    ));
    assert_selects(&value, &int(4));
}

/// The relation z = √2 + √3 + √5 + √7 owns the positive sum in (8, 9].
/// Extending the output stride with 254 zero coefficients must preserve that
/// selection. Replay the original result and test its isolator and conjugate.
#[test]
fn tensor_image_padding_keeps_the_selected_four_radical_sum() {
    let radicands = [2, 3, 5, 7];
    let sources = radicands.map(|n| root(&[-n, 0, 1], int(1), int(n)));
    let expected = radicands
        .into_iter()
        .map(sqrt)
        .fold(int(0), |sum, x| sum + x);
    let mut compact = on_axis(5, 4, ints(&[0, 1]));
    for axis in 0..4 {
        compact = compact.subtract(&on_axis(5, axis, ints(&[0, 1]))).unwrap();
    }
    assert_eq!(compact.dimensions(), &[2; 5]);
    let mut padded = vec![int(0); 16 * 256];
    let (compact_rows, _) = compact.coefficients().as_chunks::<2>();
    let (padded_rows, _) = padded.as_chunks_mut::<256>();
    for (old, new) in compact_rows.iter().zip(padded_rows) {
        new[..2].clone_from_slice(old);
    }
    let interval = IsolatedRootInterval {
        lower: int(8),
        upper: int(9),
        exact_root: None,
        distinct_root_count: 1,
    };
    for relation in [compact, tensor(&[2, 2, 2, 2, 256], padded)] {
        let report = represent_algebraic_tensor_image(&relation, &sources, &interval);
        assert_eq!(report.status, AlgebraicTensorImageStatus::Transformed);
        assert_eq!(report.elimination_count, 4);
        assert_selects(&report.representation.unwrap(), &expected);
    }
}

/// The roots of f(x) = x³ − 3x + 1 sum to zero. The roots in (−2, −1] and
/// (0, 1] therefore sum to −2 cos(2π/9), the negative of the remaining root.
/// Both f and f² must select that same root of z³ − 3z − 1 in (−2, −1].
#[test]
fn tensor_image_of_two_cubic_conjugates_keeps_the_vieta_sum() {
    let relation = tensor(&[2, 2, 2], ints(&[0, 1, -1, 0, -1, 0, 0, 0]));
    let interval = IsolatedRootInterval {
        lower: int(-2),
        upper: int(-1),
        exact_root: None,
        distinct_root_count: 1,
    };
    let expected = int(-2) * q(2, 9).cos_pi();
    for polynomial in [&[1, -3, 0, 1][..], &[1, -6, 9, 2, -6, 0, 1]] {
        let left = root(polynomial, int(-2), int(-1));
        let mut right = root(polynomial, int(0), int(1));
        right.interval_index = 1;
        let report = represent_algebraic_tensor_image(&relation, &[left, right], &interval);
        assert_eq!(report.status, AlgebraicTensorImageStatus::Transformed);
        assert_eq!(report.elimination_count, 2);
        assert_selects_root_of(&report.representation.unwrap(), &expected, &[-1, -3, 0, 1]);
    }
}

/// Linear and nonlinear eliminants obey the same witness and interval ownership
/// rules when the image is a rational point.
#[test]
fn tensor_image_rational_shortcuts_replay_the_supplied_selector() {
    let sources = [sqrt2()];
    for coefficients in [&[0, 1][..], &[0, -2, 1]] {
        let relation = on_axis(2, 1, ints(coefficients));
        let select = |lower, upper, witness: Option<i64>, count| {
            represent_algebraic_tensor_image(
                &relation,
                &sources,
                &IsolatedRootInterval {
                    lower: int(lower),
                    upper: int(upper),
                    exact_root: witness.map(int),
                    distinct_root_count: count,
                },
            )
        };
        use AlgebraicTensorImageStatus::{InvalidTransformedEvidence, NonIsolatingImageInterval};
        for (lower, upper, witness, count, status) in [
            (0, 1, None, 1, NonIsolatingImageInterval),
            (-1, 1, Some(1), 1, NonIsolatingImageInterval),
            (-1, 1, Some(2), 1, InvalidTransformedEvidence),
            (-1, 1, None, 0, NonIsolatingImageInterval),
            (-1, 1, None, 2, NonIsolatingImageInterval),
            (0, 0, None, 1, InvalidTransformedEvidence),
        ] {
            let report = select(lower, upper, witness, count);
            assert_eq!(
                report.status, status,
                "coefficients {coefficients:?}, selector ({lower},{upper},{witness:?},{count})"
            );
            assert!(report.representation.is_none());
        }
        for (lower, upper, witness) in [(-1, 0, None), (0, 1, Some(0)), (0, 0, Some(0))] {
            let report = select(lower, upper, witness, 1);
            assert_eq!(report.status, AlgebraicTensorImageStatus::Transformed);
            assert_selects(&report.representation.unwrap(), &int(0));
        }
    }
}

/// Verify polynomial images over two selected sources using independent scalar
/// equations.
#[test]
fn dense_values_construct_polynomial_images_of_selected_tuples() {
    let sources = [sqrt2(), sqrt3()];
    // x*y with an output axis.
    let product = tensor(&[2, 2, 1], ints(&[0, 0, 0, 1]));
    let image = decided(represented_dense_value_with_coefficient_precision(
        &product, &sources, -64,
    ));
    assert_selects(&image, &sqrt(6));
    let image = decided(represented_dense_value_refined(&product, &sources));
    assert_selects(&image, &sqrt(6));

    // x^2 + y at (sqrt(2), cbrt(2)) is 2 + cbrt(2).
    let sum = tensor(&[3, 2, 1], ints(&[0, 1, 0, 0, 1, 0]));
    let image = decided(represented_dense_value_refined(&sum, &[sqrt2(), cbrt2()]));
    // (x - 2)^3 = 2.
    assert_selects_root_of(&image, &(int(2) + cbrt(2)), &[-10, 12, -6, 1]);

    let constant = tensor(&[1], vec![q(7, 3)]);
    let image = decided(represented_dense_value_refined(&constant, &[]));
    assert_equal(image.exact_point_witness().unwrap(), &q(7, 3));
}

/// Reject dense image requests whose axes do not match the source tuple and output.
#[test]
fn dense_values_reject_mismatched_shapes() {
    let sources = [sqrt2(), sqrt3()];
    for polynomial in [
        tensor(&[2, 2], ints(&[0, 0, 0, 1])),
        tensor(&[2, 2, 2], ints(&[0; 8])),
    ] {
        assert_eq!(
            uncertain(represented_dense_value_refined(&polynomial, &sources)),
            UncertaintyReason::Unsupported
        );
        assert_eq!(
            uncertain(represented_dense_value_with_coefficient_precision(
                &polynomial,
                &sources,
                -64
            )),
            UncertaintyReason::Unsupported
        );
    }
}

// Tensor bases and source substitution.

/// Evaluate reconstructed coordinates on the two axes retained for six related and
/// independent inputs.
#[test]
fn affine_tensor_bases_share_axes_for_related_coordinates() {
    let s2 = sqrt2();
    let two_s2_plus_one = decided(represented_affine_coordinate(&[(&s2, &int(2))], &int(1)));
    let coordinates = [
        exact(&int(5)),
        s2.clone(),
        two_s2_plus_one,
        sqrt2_from_cubic(),
        sqrt3(),
        s2.clone(),
    ];
    let first = decided(represented_tensor_coordinates(&coordinates));
    let typed = decided(represented_tensor_coordinates(&coordinates));
    assert_eq!(first, typed);
    let (sources, polynomials) = typed;
    assert_eq!(sources.len(), 2);
    assert_selects(&sources[0], &sqrt(2));
    assert_selects(&sources[1], &sqrt(3));
    let expected = [
        int(5),
        sqrt(2),
        int(2) * sqrt(2) + int(1),
        sqrt(2),
        sqrt(3),
        sqrt(2),
    ];
    let point = [sqrt(2), sqrt(3), Real::zero()];
    assert_eq!(polynomials.len(), expected.len());
    for (polynomial, expected) in polynomials.iter().zip(&expected) {
        assert_eq!(polynomial.dimensions().len(), 3);
        assert_equal(&evaluate_tensor(polynomial, &point), expected);
    }
}

/// Check substitution of equal, reflected and independent sources in x + y.
#[test]
fn affinely_related_tensor_sources_collapse() {
    // x + y over equal, reflected and unrelated source pairs.
    let x_plus_y = tensor(&[2, 2], ints(&[0, 1, 1, 0]));
    let (merged, sources) =
        dense_substitute_affinely_related_sources(x_plus_y.clone(), &[sqrt2(), sqrt2_from_cubic()])
            .unwrap();
    assert_eq!(sources.len(), 1);
    assert_equal(&evaluate_tensor(&merged, &[sqrt(2)]), &(int(2) * sqrt(2)));

    let (merged, sources) =
        dense_substitute_affinely_related_sources(x_plus_y.clone(), &[sqrt2(), negative_sqrt2()])
            .unwrap();
    assert_eq!(sources.len(), 1);
    assert_exact_zero(&evaluate_tensor(&merged, &[sqrt(2)]));

    let (unchanged, sources) =
        dense_substitute_affinely_related_sources(x_plus_y.clone(), &[sqrt2(), cbrt2()]).unwrap();
    assert_eq!(sources.len(), 2);
    assert_eq!(unchanged, x_plus_y);

    assert!(dense_substitute_affinely_related_sources(x_plus_y, &[sqrt2()]).is_err());
}

// Vector products.

/// Check the integer dot product and oriented determinant as exact point witnesses.
#[test]
fn exact_vector_products_are_exact() {
    let first = [exact(&int(1)), exact(&int(2))];
    let second = [exact(&int(3)), exact(&int(4))];
    let [dot, cross] = decided(represented_vector_dot_cross(&first, &second));
    assert_equal(dot.exact_point_witness().unwrap(), &int(11));
    assert_equal(cross.exact_point_witness().unwrap(), &int(-2));
}

/// Swap a radical vector and an integer vector and verify the determinant sign
/// change.
#[test]
fn vector_products_with_one_exact_vector_are_affine() {
    let radical = [sqrt2(), sqrt3()];
    let rational = [exact(&int(1)), exact(&int(2))];
    let [dot, cross] = decided(represented_vector_dot_cross(&radical, &rational));
    assert_selects(&dot, &(sqrt(2) + int(2) * sqrt(3)));
    assert_selects(&cross, &(int(2) * sqrt(2) - sqrt(3)));

    let [dot, cross] = decided(represented_vector_dot_cross(&rational, &radical));
    assert_selects(&dot, &(sqrt(2) + int(2) * sqrt(3)));
    assert_selects(&cross, &(sqrt(3) - int(2) * sqrt(2)));
}

/// Verify the dot product and determinant of vectors with selected algebraic
/// components.
#[test]
fn general_vector_products_use_one_tensor_basis() {
    let [dot, cross] = decided(represented_vector_dot_cross(
        &[sqrt2(), sqrt3()],
        &[sqrt3(), sqrt2()],
    ));
    assert_selects(&dot, &(int(2) * sqrt(6)));
    assert_selects(&cross, &int(-1));

    let [dot, cross] = decided(represented_vector_dot_cross(
        &[sqrt2(), cbrt2()],
        &[cbrt2(), sqrt2()],
    ));
    // 2*sqrt(2)*cbrt(2) = 2^(11/6), and 2 - cbrt(4) solves (2 - x)^3 = 4.
    assert_selects_root_of(
        &dot,
        &(int(2) * sqrt(2) * cbrt(2)),
        &[-2048, 0, 0, 0, 0, 0, 1],
    );
    assert_selects_root_of(&cross, &(int(2) - cbrt(2) * cbrt(2)), &[-4, 12, -6, 1]);
}

/// Exercise an unproved zero component and invalid root evidence in paired product
/// construction.
#[test]
fn vector_products_report_undecided_and_unsupported_components() {
    // The exact second vector (u, 0) has u = 0 exactly, but not provably.
    let undecided = [exact(&unknown_zero()), exact(&Real::zero())];
    assert_eq!(
        uncertain(represented_vector_dot_cross(
            &[sqrt2(), sqrt3()],
            &undecided
        )),
        UncertaintyReason::Predicate
    );
    assert_eq!(
        uncertain(represented_vector_dot_cross(
            &[non_unit_root(), sqrt3()],
            &[exact(&int(1)), exact(&int(2))]
        )),
        UncertaintyReason::Unsupported
    );
}

// Tensor ratios.

/// Verify cancellation, proportional polynomials, Möbius images and a cubic quotient
/// with a nonlinear numerator.
#[test]
fn rank_one_tensor_ratios_cancel_common_content() {
    let sources = [sqrt2()];
    // (x + 1)(x - 3) / (x - 3) = x + 1.
    let image = decided(represented_tensor_ratio(
        &tensor(&[3, 1], ints(&[-3, -2, 1])),
        &tensor(&[2, 1], ints(&[-3, 1])),
        &sources,
    ));
    assert_selects(&image, &(sqrt(2) + int(1)));

    // (2x + 2) / (x + 1) = 2.
    let image = decided(represented_tensor_ratio(
        &tensor(&[2, 1], ints(&[2, 2])),
        &tensor(&[2, 1], ints(&[1, 1])),
        &sources,
    ));
    assert_selects(&image, &int(2));

    // (x + 1) / (x - 1) = (sqrt(2) + 1)^2 = 3 + 2*sqrt(2).
    let image = decided(represented_tensor_ratio(
        &tensor(&[2, 1], ints(&[1, 1])),
        &tensor(&[2, 1], ints(&[-1, 1])),
        &sources,
    ));
    assert_selects(&image, &(int(3) + int(2) * sqrt(2)));

    // x^2 / (x + 1) at cbrt(2) needs the general image.
    let image = decided(represented_tensor_ratio(
        &tensor(&[3, 1], ints(&[0, 0, 1])),
        &tensor(&[2, 1], ints(&[1, 1])),
        &[cbrt2()],
    ));
    // x = c^2/(c + 1) with c^3 = 2 eliminates to 3x^3 + 6x^2 - 4 = 0.
    assert_selects_root_of(
        &image,
        &(cbrt(2) * cbrt(2) / (cbrt(2) + int(1))).unwrap(),
        &[-4, 0, 6, 3],
    );
}

/// Keep zeros of the original denominator as boundaries, including after apparent
/// cancellation.
#[test]
fn tensor_ratios_with_a_vanishing_denominator_are_boundaries() {
    // (x^2 - 2)(x + 1) / (x^2 - 2) at sqrt(2): the common factor vanishes.
    assert_eq!(
        uncertain(represented_tensor_ratio(
            &tensor(&[4, 1], ints(&[-2, -2, 1, 1])),
            &tensor(&[3, 1], ints(&[-2, 0, 1])),
            &[sqrt2()],
        )),
        UncertaintyReason::Boundary
    );
    // (x + 1) / (x - sqrt(2)) over the coefficient field Q(sqrt(2)).
    assert_eq!(
        uncertain(represented_tensor_ratio(
            &tensor(&[2, 1], ints(&[1, 1])),
            &tensor(&[2, 1], vec![-sqrt(2), int(1)]),
            &[sqrt2()],
        )),
        UncertaintyReason::Boundary
    );
    // x / (y^2 - 3) at (sqrt(2), sqrt(3)).
    assert_eq!(
        uncertain(represented_tensor_ratio(
            &tensor(&[2, 1, 1], ints(&[0, 1])),
            &tensor(&[1, 3, 1], ints(&[-3, 0, 1])),
            &[sqrt2(), sqrt3()],
        )),
        UncertaintyReason::Boundary
    );
}

/// Distinguish √3 − √2 from zero before using its reciprocal.
#[test]
fn multi_source_tensor_ratios_refine_until_the_denominator_separates() {
    let sources = [sqrt2(), sqrt3()];
    // x / y.
    let image = decided(represented_tensor_ratio(
        &tensor(&[2, 1, 1], ints(&[0, 1])),
        &tensor(&[1, 2, 1], ints(&[0, 1])),
        &sources,
    ));
    assert_selects(&image, &(sqrt(2) / sqrt(3)).unwrap());

    // 1 / (y - x): the initial denominator enclosure [-1, 1] contains zero.
    let image = decided(represented_tensor_ratio(
        &tensor(&[1, 1, 1], ints(&[1])),
        &tensor(&[2, 2, 1], ints(&[0, 1, -1, 0])),
        &sources,
    ));
    assert_selects(&image, &(sqrt(3) + sqrt(2)));

    assert_eq!(
        uncertain(represented_tensor_ratio(
            &tensor(&[2, 1], ints(&[0, 1])),
            &tensor(&[2, 1, 1], ints(&[0, 1])),
            &sources,
        )),
        UncertaintyReason::Unsupported
    );
}

// Nested ratios `(A + B*sqrt(S)) / (C + D*sqrt(S))`.

/// Check the scalar radical quotient (1 + √2) / 2 without tuple sources.
#[test]
fn nested_ratios_without_tensor_axes_are_mobius_images_of_the_radical() {
    // (1 + sqrt(2)) / 2.
    let image = decided(represented_tensor_nested_ratio(
        &tensor(&[1], ints(&[1])),
        &tensor(&[1], ints(&[1])),
        &tensor(&[1], ints(&[2])),
        &tensor(&[1], ints(&[0])),
        &tensor(&[1], ints(&[2])),
        &[],
        &sqrt2(),
    ));
    assert_selects(&image, &((int(1) + sqrt(2)) / int(2)).unwrap());
}

/// A locally valid signed root must square to the supplied discriminant at the selected tuple.
/// Overlapping isolators alone cannot certify that identity.
#[test]
fn nested_ratio_rejects_an_unrelated_signed_radical() {
    for sources in [vec![sqrt3()], vec![]] {
        let dimensions = vec![1; sources.len() + 1];
        let zero = tensor(&dimensions, ints(&[0]));
        let one = tensor(&dimensions, ints(&[1]));
        let three = if sources.is_empty() {
            tensor(&dimensions, ints(&[3]))
        } else {
            tensor(&[3, 1], ints(&[0, 0, 1]))
        };
        for radical in [sqrt2(), negative_sqrt2()] {
            let result = represented_tensor_nested_ratio(
                &zero, &one, &one, &zero, &three, &sources, &radical,
            );
            assert!(
                matches!(
                    result,
                    Classification::Uncertain(UncertaintyReason::Unsupported)
                ),
                "accepted inconsistent radical with {} tensor axes: {result:?}",
                sources.len()
            );
        }
    }
}

/// Select either real fourth root of two using a discriminant equal to the positive √2.
/// Its negative conjugate has the same defining polynomial and must be rejected.
#[test]
fn nested_ratio_validates_the_discriminant_at_the_selected_conjugate() {
    let x = tensor(&[2, 1], ints(&[0, 1]));
    let zero = tensor(&[1, 1], ints(&[0]));
    let one = tensor(&[1, 1], ints(&[1]));
    let expected = sqrt(2).sqrt().unwrap();
    for (lower, upper, value) in [(1, 2, expected.clone()), (-2, -1, -expected)] {
        let radical = root(&[-2, 0, 0, 0, 1], int(lower), int(upper));
        let image = decided(represented_tensor_nested_ratio(
            &zero,
            &one,
            &one,
            &zero,
            &x,
            &[sqrt2()],
            &radical,
        ));
        assert_selects_root_of(&image, &value, &[-2, 0, 0, 0, 1]);
        assert_eq!(
            uncertain(represented_tensor_nested_ratio(
                &zero,
                &one,
                &one,
                &zero,
                &x,
                &[negative_sqrt2()],
                &radical,
            )),
            UncertaintyReason::Unsupported
        );
    }
}

/// Exhausting the shared refinement budget cannot publish a quotient. Retry the same
/// selections outside the exhausted scope, on the positive real fourth-root sheet.
#[test]
fn nested_ratio_discriminant_validation_preserves_exhaustion_and_retry() {
    let radical = root(&[-2, 0, 0, 0, 1], int(1), int(2));
    let x = tensor(&[2, 1], ints(&[0, 1]));
    let zero = constant(2, int(0));
    let one = constant(2, int(1));
    let sources = [sqrt2()];
    let quotient =
        || represented_tensor_nested_ratio(&zero, &one, &one, &zero, &x, &sources, &radical);
    let exhausted = work_budget::with_budget(WorkBudget::ZERO, || {
        assert_eq!(uncertain(quotient()), UncertaintyReason::BudgetExhausted);
    });
    let denied = exhausted.result.unwrap_err();
    assert_eq!((denied.limit(), denied.used()), (0, 0));
    assert!(denied.requested() > 0);
    assert_selects_root_of(
        &decided(quotient()),
        &sqrt(2).sqrt().unwrap(),
        &[-2, 0, 0, 0, 1],
    );
}

/// Verify both radical sheets and a nonconstant quotient using the selected √3.
#[test]
fn nested_ratios_over_selected_tuples() {
    let sources = [sqrt3()];
    let x = tensor(&[2, 1], ints(&[0, 1]));
    let one = tensor(&[1, 1], ints(&[1]));
    let zero = tensor(&[1, 1], ints(&[0]));
    let minus_one = tensor(&[1, 1], ints(&[-1]));
    let two = tensor(&[1, 1], ints(&[2]));

    // (x + sqrt(2)) / 1.
    let image = decided(represented_tensor_nested_ratio(
        &x,
        &one,
        &one,
        &zero,
        &two,
        &sources,
        &sqrt2(),
    ));
    assert_selects(&image, &(sqrt(3) + sqrt(2)));

    // The negative radical sheet: (x - sqrt(2)) / 1.
    let image = decided(represented_tensor_nested_ratio(
        &x,
        &one,
        &one,
        &zero,
        &two,
        &sources,
        &negative_sqrt2(),
    ));
    assert_selects(&image, &(sqrt(3) - sqrt(2)));

    // (x + sqrt(2)) / (x - sqrt(2)) = (sqrt(3) + sqrt(2))^2 = 5 + 2*sqrt(6).
    let image = decided(represented_tensor_nested_ratio(
        &x,
        &one,
        &x,
        &minus_one,
        &two,
        &sources,
        &sqrt2(),
    ));
    assert_selects(&image, &(int(5) + int(2) * sqrt(6)));
}

/// Identify polynomial and sheet-specific denominator zeros and reject malformed
/// tensor rank.
#[test]
fn nested_ratios_with_vanishing_denominators_are_boundaries() {
    let sources = [sqrt3()];
    let x = tensor(&[2, 1], ints(&[0, 1]));
    let one = tensor(&[1, 1], ints(&[1]));
    let zero = tensor(&[1, 1], ints(&[0]));
    // Denominator x^2 - 3.
    assert_eq!(
        uncertain(represented_tensor_nested_ratio(
            &x,
            &one,
            &tensor(&[3, 1], ints(&[-3, 0, 1])),
            &zero,
            &tensor(&[1, 1], ints(&[2])),
            &sources,
            &sqrt2(),
        )),
        UncertaintyReason::Boundary
    );
    // Denominator x - sqrt(3) on the positive sheet of sqrt(3).
    assert_eq!(
        uncertain(represented_tensor_nested_ratio(
            &x,
            &one,
            &x,
            &tensor(&[1, 1], ints(&[-1])),
            &tensor(&[1, 1], ints(&[3])),
            &sources,
            &sqrt3(),
        )),
        UncertaintyReason::Boundary
    );
    // Wrong rank.
    assert_eq!(
        uncertain(represented_tensor_nested_ratio(
            &tensor(&[2], ints(&[0, 1])),
            &one,
            &one,
            &zero,
            &one,
            &sources,
            &sqrt2(),
        )),
        UncertaintyReason::Unsupported
    );
}

// Line intersections.

/// Verify the two coordinates of a crossing and the outcomes for parallel lines and
/// mixed tensor ranks.
#[test]
fn projective_line_intersections_share_one_determinant() {
    let sources = [sqrt2()];
    let one = tensor(&[1, 1], ints(&[1]));
    let minus_one = tensor(&[1, 1], ints(&[-1]));
    let zero = tensor(&[1, 1], ints(&[0]));
    let minus_x = tensor(&[2, 1], ints(&[0, -1]));
    // x + y - sqrt(2) = 0 and x - y = 0 meet at (sqrt(2)/2, sqrt(2)/2).
    let [x, y] = decided(represented_projective_line_intersection(
        [one.clone(), one.clone(), minus_x.clone()],
        [one.clone(), minus_one.clone(), zero.clone()],
        &sources,
    ));
    let half_sqrt2 = (sqrt(2) / int(2)).unwrap();
    assert_selects(&x, &half_sqrt2);
    assert_selects(&y, &half_sqrt2);

    // Parallel lines x + y = sqrt(2) and x + y = 0 have a zero determinant.
    assert_eq!(
        uncertain(represented_projective_line_intersection(
            [one.clone(), one.clone(), minus_x.clone()],
            [one.clone(), one.clone(), zero.clone()],
            &sources,
        )),
        UncertaintyReason::Predicate
    );
    // Mixed ranks cannot be multiplied.
    assert_eq!(
        uncertain(represented_projective_line_intersection(
            [one.clone(), one.clone(), minus_x],
            [tensor(&[1], ints(&[1])), minus_one, zero],
            &sources,
        )),
        UncertaintyReason::Unsupported
    );
}

// Constants, degenerate isolators and continued refinement.

/// Check constant images under outward rounding and distinguish a zero denominator.
#[test]
fn tensor_values_without_sources_are_exact_constants() {
    // A dyadic constant survives outward dyadic coefficient rounding exactly.
    let image = decided(represented_dense_value_with_coefficient_precision(
        &tensor(&[1], vec![q(3, 4)]),
        &[],
        -64,
    ));
    assert_equal(image.exact_point_witness().unwrap(), &q(3, 4));
    // 7/3 is rounded to a dyadic enclosure; any decided value is still 7/3.
    match represented_dense_value_with_coefficient_precision(&tensor(&[1], vec![q(7, 3)]), &[], -64)
    {
        Classification::Decided(image) => assert_selects(&image, &q(7, 3)),
        Classification::Uncertain(reason) => assert_eq!(reason, UncertaintyReason::Predicate),
    }

    let image = decided(represented_tensor_ratio(
        &tensor(&[1], ints(&[6])),
        &tensor(&[1], ints(&[3])),
        &[],
    ));
    assert_selects(&image, &int(2));
    assert_eq!(
        uncertain(represented_tensor_ratio(
            &tensor(&[1], ints(&[6])),
            &tensor(&[1], ints(&[0])),
            &[],
        )),
        UncertaintyReason::Boundary
    );
}

/// Separate √2 − √3 from its conjugate and certify the corresponding reciprocal.
#[test]
fn refined_dense_values_separate_conjugate_images() {
    // x - y at (sqrt(2), sqrt(3)). The first enclosure [-1, 1] contains both
    // real conjugates +-(sqrt(3) - sqrt(2)), so the sources must be refined.
    let difference = tensor(&[2, 2, 1], ints(&[0, -1, 1, 0]));
    let sources = [sqrt2(), sqrt3()];
    let image = decided(represented_dense_value_refined(&difference, &sources));
    assert_selects(&image, &(sqrt(2) - sqrt(3)));

    let mut blocked = None;
    let outcome = work_budget::with_budget(
        WorkBudget {
            refinements: 0,
            promotions: 64,
        },
        || blocked = Some(represented_dense_value_refined(&difference, &sources)),
    );
    assert_eq!(outcome.result.unwrap_err().kind(), WorkKind::RootRefinement);
    assert_eq!(
        blocked.unwrap(),
        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
    );

    // 1 / (y - x) needs the same refinement before its denominator separates.
    let mut ratio = None;
    let outcome = work_budget::with_budget(
        WorkBudget {
            refinements: 0,
            promotions: 1024,
        },
        || {
            ratio = Some(represented_tensor_ratio(
                &tensor(&[1, 1, 1], ints(&[1])),
                &tensor(&[2, 2, 1], ints(&[0, 1, -1, 0])),
                &sources,
            ))
        },
    );
    assert!(outcome.result.is_err());
    assert_eq!(
        ratio.unwrap(),
        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
    );
}

/// Select √2 + ∛2 from irrational singleton intervals without stored point witnesses.
#[test]
fn point_isolators_without_witnesses_use_certified_dyadic_image_bounds() {
    // Interval arithmetic over [sqrt(2), sqrt(2)] and [cbrt(2), cbrt(2)]
    // collapses to the single irrational endpoint sqrt(2) + cbrt(2).
    let s2 = point_isolator(&[-2, 0, 1], sqrt(2));
    let c2 = point_isolator(&[-2, 0, 0, 1], cbrt(2));
    let image = decided(represented_affine_coordinate(
        &[(&s2, &int(1)), (&c2, &int(1))],
        &Real::zero(),
    ));
    assert_selects_root_of(&image, &(sqrt(2) + cbrt(2)), &[-4, -24, 12, -4, -6, 0, 1]);
}

/// Solutions of `q^2 - 3 p^2 = 1`, so `p*sqrt(3) - q = -1/(q + p*sqrt(3))`.
fn pell_three(iterations: usize) -> (Real, Real) {
    let (mut q, mut p) = (int(2), int(1));
    for _ in 0..iterations {
        let next_q = int(2) * &q + int(3) * &p;
        let next_p = &q + int(2) * &p;
        q = next_q;
        p = next_p;
    }
    assert_exact_zero(&(&q * &q - int(3) * &p * &p - int(1)));
    (q, p)
}

/// The two conjugate quadratics have constant term one. The small roots
/// have opposite signs, even when the isolators still straddle zero.
#[test]
fn pell_images_have_certified_signs_without_approximation() {
    let (q, p) = pell_three(40);
    for (coefficients, sign) in [
        (vec![-q.clone(), p.clone()], RealSign::Negative),
        (vec![q, -p], RealSign::Positive),
    ] {
        let mut image = decided(represented_dense_value_refined(
            &tensor(&[2, 1], coefficients),
            &[sqrt3()],
        ));
        assert_eq!(
            represented_strict_sign(&image),
            Classification::Decided(sign)
        );
        for mode in [
            Mode::Strict,
            Mode::Approximate,
            Mode::StrictPassOfApproximate,
        ] {
            let policy = Policy::new(mode);
            assert_eq!(decided(represented_policy_sign(&image, &policy)), sign);
            assert_eq!(policy.observed.get(), 0);
        }
        image.interval.exact_root = Some(Real::zero());
        assert!(!image.has_valid_local_evidence());
        assert_eq!(
            represented_strict_sign(&image),
            Classification::Uncertain(UncertaintyReason::Predicate)
        );
    }
}

/// Use a Pell identity to distinguish a tiny nonzero denominator from a true pole.
#[test]
fn nearly_vanishing_denominators_are_never_misclassified() {
    // p is about 2^76. Even 128 bisections of sqrt(3) cannot exclude
    // zero from the enclosure of p*sqrt(3) - q, about -2^-78.
    let (q, p) = pell_three(40);
    let one = tensor(&[1, 1], ints(&[1]));
    let zero = tensor(&[1, 1], ints(&[0]));
    let expected = -(&q + &p * sqrt(3));
    let nested = || {
        represented_tensor_nested_ratio(
            &one,
            &zero,
            &tensor(&[2, 1], vec![-q.clone(), p.clone()]),
            &zero,
            &tensor(&[1, 1], ints(&[2])),
            &[sqrt3()],
            &sqrt2(),
        )
    };
    let ordinary = || {
        represented_tensor_ratio(
            &tensor(&[1, 1, 1], ints(&[1])),
            &tensor(&[1, 2, 1], vec![-q.clone(), p.clone()]),
            &[sqrt2(), sqrt3()],
        )
    };
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::reset();
    for quotient in [&nested as &dyn Fn() -> _, &ordinary] {
        let denied = work_budget::with_budget(WorkBudget::ZERO, || {
            assert_eq!(uncertain(quotient()), UncertaintyReason::BudgetExhausted);
        });
        assert_eq!(denied.result.unwrap_err().used(), 0);
        #[cfg(feature = "dispatch-trace")]
        let _guard = hyperreal::dispatch_trace::recording_scope();
        assert_selects(&decided(quotient()), &expected);
    }
    #[cfg(feature = "dispatch-trace")]
    {
        let trace = hyperreal::dispatch_trace::take_trace();
        for operation in [
            "represented-nested-ratio-image-separation",
            "represented-ratio-image-separation",
        ] {
            assert_eq!(
                trace.path_count("hypersolve", operation, "unbounded-cold-continuation"),
                1
            );
        }
    }
}

/// Solutions of `q^2 - 2 p^2 = -1` after an even number of steps.
fn pell_two(iterations: usize) -> (Real, Real) {
    assert!(iterations.is_multiple_of(2));
    let (mut q, mut p) = (int(1), int(1));
    for _ in 0..iterations {
        let next_q = &q + int(2) * &p;
        let next_p = &q + &p;
        q = next_q;
        p = next_p;
    }
    assert_exact_zero(&(&q * &q - int(2) * &p * &p + int(1)));
    (q, p)
}

/// Separate fourth-root images beyond 128 bisections and check their independent
/// polynomial relation.
#[test]
fn close_conjugate_images_continue_refinement_after_the_bounded_rounds() {
    // With y = 2^(1/4) and p*sqrt(2) - q = 1/(p*sqrt(2) + q), about 2^-143,
    // the image z = y*(p*y^2 - q) and its real conjugate -z (from -y) are
    // closer than the 64- and 128-step quotient rounds can separate.
    let (pell_q, pell_p) = pell_two(112);
    let fourth_root = root(&[-2, 0, 0, 0, 1], int(1), int(2));
    let numerator = tensor(
        &[4, 1],
        vec![Real::zero(), -pell_q.clone(), Real::zero(), pell_p.clone()],
    );
    let value = sqrt(2).sqrt().unwrap() * (&pell_p * sqrt(2) - &pell_q);
    assert_strictly_between(&value, &Real::zero(), &q(1, 1 << 62));
    // z^2 + 4pq = (2p^2 + q^2) y^2, so (z^2 + 4pq)^2 = 2(2p^2 + q^2)^2.
    let (p_rational, q_rational) = (rational(&pell_p), rational(&pell_q));
    let pq = &p_rational * &q_rational;
    let norm = &(&(&p_rational * &p_rational) * &hyperreal::Rational::new(2))
        + &(&q_rational * &q_rational);
    let minimal = [
        &(&(&pq * &pq) * &hyperreal::Rational::new(16))
            - &(&(&norm * &norm) * &hyperreal::Rational::new(2)),
        hyperreal::Rational::zero(),
        &pq * &hyperreal::Rational::new(8),
        hyperreal::Rational::zero(),
        hyperreal::Rational::one(),
    ];

    let image = decided(represented_tensor_ratio(
        &numerator,
        &tensor(&[1, 1], ints(&[1])),
        std::slice::from_ref(&fourth_root),
    ));
    assert_selects_root_of_rationals(&image, &value, &minimal);

    let zero = tensor(&[1, 1], ints(&[0]));
    let image = decided(represented_tensor_nested_ratio(
        &numerator,
        &zero,
        &tensor(&[1, 1], ints(&[1])),
        &zero,
        &tensor(&[1, 1], ints(&[2])),
        std::slice::from_ref(&fourth_root),
        &sqrt2(),
    ));
    assert_selects_root_of_rationals(&image, &value, &minimal);

    // The direct constructors must select the same value without the
    // tensor quotient's independent refinement loop.
    let map = [int(0), -pell_q, int(0), pell_p];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || transform_algebraic_root_polynomial_image(&fourth_root, &map, policy);
        let denied = work_budget::with_budget(
            WorkBudget {
                promotions: 1,
                refinements: 511,
            },
            || {
                let stopped = run();
                assert_eq!(
                    stopped.status,
                    AlgebraicRootPolynomialImageStatus::BudgetExhausted
                );
                assert!(stopped.representation.is_none());
            },
        );
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(denied.usage.refinements, 511);
        let retry = work_budget::with_budget(
            WorkBudget {
                promotions: 1,
                refinements: 512,
            },
            run,
        );
        let report = retry.result.unwrap();
        assert_eq!(retry.usage.refinements, 512);
        assert_eq!(
            report.status,
            AlgebraicRootPolynomialImageStatus::Transformed
        );
        assert_selects_root_of_rationals(&report.representation.unwrap(), &value, &minimal);
        let direct = transform_algebraic_root_rational_image(&fourth_root, &map, &[int(1)], policy);
        assert_eq!(direct.status, AlgebraicRootRationalImageStatus::Transformed);
        assert!(direct.numerator_image.is_none());
        assert_selects_root_of_rationals(&direct.representation.unwrap(), &value, &minimal);
    }
}

/// Require typed rejection of a non-unit source in nested ratios, line intersections
/// and dense images.
#[test]
fn constructions_over_invalid_sources_are_unsupported() {
    let invalid = non_unit_root();
    let x = tensor(&[2, 1], ints(&[0, 1]));
    let one = tensor(&[1, 1], ints(&[1]));
    let zero = tensor(&[1, 1], ints(&[0]));
    let minus_one = tensor(&[1, 1], ints(&[-1]));
    assert_eq!(
        uncertain(represented_tensor_nested_ratio(
            &x,
            &one,
            &one,
            &zero,
            &tensor(&[1, 1], ints(&[2])),
            std::slice::from_ref(&invalid),
            &sqrt2(),
        )),
        UncertaintyReason::Unsupported
    );
    assert_eq!(
        uncertain(represented_projective_line_intersection(
            [one.clone(), one.clone(), tensor(&[2, 1], ints(&[0, -1]))],
            [one, minus_one, zero],
            std::slice::from_ref(&invalid),
        )),
        UncertaintyReason::Unsupported
    );
    assert_eq!(
        uncertain(represented_dense_value_refined(
            &tensor(&[2, 1], ints(&[0, 1])),
            &[invalid]
        )),
        UncertaintyReason::Unsupported
    );
}

/// Decline sum and product bounds when strict predicates cannot order the source
/// endpoints.
#[test]
fn unresolved_source_enclosures_have_no_tensor_interval() {
    // An isolator [u, 2u] whose endpoints are both exact zeroes that STRICT
    // cannot order: products over it cannot be bounded.
    let unresolved = unchecked_root(ints(&[0, 1]), unknown_zero(), int(2) * unknown_zero());
    let sources = [sqrt2(), unresolved];
    // x*y + 1 and x + y.
    assert!(dense_image_interval(&xy_plus_one(), &sources, Default::default()).is_err());
    assert!(
        dense_image_interval(
            &tensor(&[2, 2, 1], ints(&[0, 1, 1, 0])),
            &sources,
            Default::default()
        )
        .is_err()
    );
}

/// Retain the field diagnostic across formatting and conversion to the test context
/// error.
#[test]
fn field_invariant_errors_display_their_message() {
    let error = FieldInvariantError("selected sheet lost".to_owned());
    assert_eq!(error.to_string(), "selected sheet lost");
    let source: &dyn std::error::Error = &error;
    assert!(source.source().is_none());
    assert_eq!(
        ContextError::from(error),
        ContextError::Invariant("selected sheet lost".to_owned())
    );
}

/// Even exact point vectors may not publish their products after a
/// denied refinement. A fresh scope still certifies the original pair.
#[test]
fn denied_point_products_preserve_the_work_reason() {
    let x = [exact(&int(1)), exact(&int(0))];
    let y = [exact(&int(0)), exact(&int(1))];
    let products = || represented_vector_dot_cross(&x, &y);
    assert_eq!(
        decided(represented_tensor_coordinates(&[])),
        (vec![], vec![])
    );
    let stopped = work_budget::with_budget(WorkBudget::ZERO, || {
        work_budget::consume(WorkKind::RootRefinement, 1).unwrap_err();
        assert_eq!(
            represented_tensor_coordinates(&[]),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
        assert_eq!(
            represented_tensor_coordinates(&x),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
        assert_eq!(
            products(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::RootRefinement);
    let [dot, cross] = decided(products());
    assert_eq!(dot.exact_point_witness(), Some(&int(0)));
    assert_eq!(cross.exact_point_witness(), Some(&int(1)));
}

/// The common root of x² − 2 and (x − 3)(x² − 2) needs no change
/// of variable. Different degrees rule out the centered polynomial
/// shortcut. Stale point data cannot establish identity even with itself.
#[test]
fn selected_relations_replay_identity_and_preserve_denial() {
    let left = sqrt2();
    let right = sqrt2_from_cubic();
    let identity = AlgebraicRootAffineRelation {
        scale: int(1),
        offset: int(0),
    };
    for other in [&left, &right] {
        let order = || represented_order(&left, other);
        let relation = || represented_affine_relation(&left, other);
        let stopped = work_budget::with_budget(WorkBudget::ZERO, || {
            work_budget::consume(WorkKind::RootRefinement, 1).unwrap_err();
            assert_eq!(
                order(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
            assert_eq!(
                relation(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(decided(order()), Ordering::Equal);
        assert_eq!(decided(relation()).as_ref(), Some(&identity));
    }
    assert_eq!(
        decided(represented_order(&left, &cbrt2())),
        Ordering::Greater
    );
    assert!(decided(represented_affine_relation(&left, &cbrt2())).is_none());
    let mut stale = exact(&int(3));
    stale.interval.exact_root = Some(int(4));
    for other in [&stale, &left] {
        assert_eq!(
            represented_order(&stale, other),
            Classification::Uncertain(UncertaintyReason::Unsupported)
        );
        assert_eq!(
            represented_affine_relation(&stale, other),
            Classification::Uncertain(UncertaintyReason::Unsupported)
        );
    }
}

/// Each advance on the cubic compares its staged bracket before
/// publication. Smaller requests reuse the last completed selection.
#[cfg(feature = "dispatch-trace")]
#[test]
fn refinement_publication_trace() {
    use hyperreal::dispatch_trace as trace;
    let source = cbrt2();
    let mut owner = decided(RepresentedRootRefinement::new(&source));
    for (steps, advances) in [(0, 0), (2, 1), (4, 1), (8, 1), (4, 0), (16, 1)] {
        trace::reset();
        let selection = trace::with_recording(|| decided(owner.refine_to(steps)).clone());
        let snapshot = trace::take_trace();
        assert_eq!(
            snapshot.path_count("hypersolve", "represented-root-refinement", "advance"),
            advances
        );
        assert_eq!(
            snapshot.path_count("rational", "comparison", "dyadic-borrowed-digits"),
            advances
        );
        assert_eq!(snapshot.correlation_summary().approximation_events, 0);
        assert_selects_root_of(&selection, &cbrt(2), CBRT2);
    }
}

/// At √2 the denominator is 2⁻¹⁶⁰. Its two nearby zeros lie on other
/// selections. The original denominator is tested even for q/q.
#[test]
fn unary_domain_separates_foreign_zeros_and_retains_selected_poles() {
    use AlgebraicRootRationalImageStatus as Status;
    let source = sqrt2();
    let one = ints(&[1]);
    let delta = int(2).powi_i64(-160).unwrap();
    let denominator = [&delta - int(2), int(0), int(1)];
    let zero = ints(&[-2, 0, 1]);
    let expected = int(2).powi_i64(160).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || {
            transform_algebraic_root_rational_images(
                &source,
                [&one, &denominator],
                &denominator,
                policy,
            )
        };
        let [inverse, identity] = run();
        for (report, value) in [(inverse, &expected), (identity, &int(1))] {
            assert_eq!(report.status, Status::Transformed);
            assert_eq!(
                report.representation.unwrap().exact_point_witness(),
                Some(value)
            );
        }
        let denied = work_budget::with_budget(
            WorkBudget {
                promotions: 0,
                refinements: 64,
            },
            || {
                for report in run() {
                    assert_eq!(report.status, Status::BudgetExhausted);
                    assert!(report.representation.is_none());
                }
            },
        );
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let retry = work_budget::with_budget(
            WorkBudget {
                promotions: 0,
                refinements: 256,
            },
            run,
        );
        assert_eq!(retry.usage.refinements, 256);
        assert_eq!(retry.result.unwrap(), run());
        let pole = work_budget::with_budget(WorkBudget::ZERO, || {
            transform_algebraic_root_rational_image(&source, &zero, &zero, policy)
        });
        assert_eq!(
            pole.result.unwrap().status,
            Status::CertifiedZeroDenominator
        );
    }
}

/// For x=±√2 the images (2¹⁰⁰ x²+x)/(1+x²) are (2¹⁰¹±√2)/3.
/// Their broad first bounds contain both candidates even for the
/// positive selection of x(x²−2). Reuse the same equation on both.
#[test]
fn unary_quotient_separates_conjugates_after_cache_retry() {
    use AlgebraicRootRationalImageStatus as Status;
    let scale = int(2).powi_i64(100).unwrap();
    let center = &scale * int(2);
    let numerator = vec![int(0), int(1), scale];
    let denominator = ints(&[1, 0, 1]);
    let relation = [&center * &center - int(2), -int(6) * &center, int(9)].map(|v| rational(&v));
    let positive = root(&[0, -2, 0, 1], int(1), int(2));
    let negative = root(&[0, -2, 0, 1], int(-2), int(-1));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let map = AlgebraicRootRationalMap::new(
            positive.polynomial_coefficients.clone(),
            numerator.clone(),
            denominator.clone(),
            policy,
        );
        let stopped = work_budget::with_budget(
            WorkBudget {
                promotions: 1,
                refinements: 64,
            },
            || {
                let report = map.transform(&positive);
                assert_eq!(report.status, Status::BudgetExhausted);
                assert!(report.representation.is_none() && report.numerator_image.is_none());
            },
        );
        assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::RootRefinement);
        for (source, sign) in [(&positive, 1), (&negative, -1)] {
            let report = map.transform(source);
            assert_eq!(report.status, Status::Transformed);
            assert!(report.quotient.is_none());
            let expected = ((&center + int(sign) * sqrt(2)) / int(3)).unwrap();
            assert_selects_root_of_rationals(&report.representation.unwrap(), &expected, &relation);
            let warmed = work_budget::with_budget(
                WorkBudget {
                    promotions: 0,
                    refinements: 128,
                },
                || map.transform(source),
            );
            assert_eq!(warmed.usage.refinements, 128);
            assert_eq!(warmed.result.unwrap().status, Status::Transformed);
        }
    }
}

/// Inactive axes can outnumber stack frames. Retain every selector but
/// evaluate only the two nonconstant axes of 1 + x + 2y + 3xy.
#[test]
fn interval_depth_depends_on_active_axes() {
    let rank = 8192;
    let mut dimensions = vec![1; rank];
    dimensions[rank / 3] = 2;
    dimensions[rank * 2 / 3] = 2;
    let polynomial = tensor(&dimensions, ints(&[1, 2, 1, 3]));
    let mut sources = vec![exact(&int(2)); rank];
    sources[rank * 2 / 3] = exact(&int(3));
    let expected = RealInterval {
        lower: int(27),
        upper: int(27),
    };
    assert_eq!(
        dense_polynomial_interval(&polynomial, &sources, Default::default()),
        Ok(expected.clone())
    );
    dimensions.push(1);
    let image = tensor(&dimensions, ints(&[1, 2, 1, 3]));
    assert_eq!(
        dense_image_interval(&image, &sources, Default::default()),
        Ok(expected)
    );
    // A stored unit extent does not license ignoring its source evidence.
    sources[rank - 1] = non_unit_root();
    assert_eq!(
        dense_image_interval(&image, &sources, Default::default()),
        Err(UncertaintyReason::Unsupported)
    );
}
