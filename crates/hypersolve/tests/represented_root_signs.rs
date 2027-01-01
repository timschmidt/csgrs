//! Policy-qualified signs of represented values and dense tensor values at
//! selected root tuples.
//!
//! Expected signs come from exact identities or from certified `hyperreal`
//! signs of the same closed forms. At the approximate terminal an unresolved
//! enclosure can yield zero even for a nonzero value. Check the receipt and
//! require a subsequent strict query to recover the certified sign when possible.

/// Shared selected roots, exact scalar oracles and receipt-recording test contexts.
#[path = "support/represented_roots.rs"]
mod support;

use std::cmp::Ordering;

use hyperreal::{Real, RealSign};
use hypersolve::classification::{Classification, UncertaintyReason};
use hypersolve::radical_expression::TwoSquareRootExpression;
use hypersolve::tensor_support::dense_tensor_with_output_axis;
use hypersolve::*;
use support::*;

/// Enumerate all certified signs for the exhaustive two-component table.
const SIGNS: [RealSign; 3] = [RealSign::Negative, RealSign::Zero, RealSign::Positive];

/// Encode a certified sign by its signed unit for the independent addition table.
fn signum(sign: RealSign) -> i64 {
    match sign {
        RealSign::Negative => -1,
        RealSign::Zero => 0,
        RealSign::Positive => 1,
    }
}

/// `x` on the single source axis.
fn x() -> DenseTensorPolynomial {
    on_axis(1, 0, ints(&[0, 1]))
}

/// Store a constant integer coefficient on one source axis.
fn c(value: i64) -> DenseTensorPolynomial {
    constant(1, int(value))
}

/// Build the polynomial with the given intercept and slope on the first axis.
fn linear(constant_term: i64, slope: i64) -> DenseTensorPolynomial {
    on_axis(1, 0, ints(&[constant_term, slope]))
}

/// Assemble coefficients for 1, √A, √B and √A√B in this order.
fn two_root(
    rational: DenseTensorPolynomial,
    first: DenseTensorPolynomial,
    second: DenseTensorPolynomial,
    product: DenseTensorPolynomial,
) -> TwoSquareRootExpression<DenseTensorPolynomial> {
    TwoSquareRootExpression {
        rational,
        first,
        second,
        product,
    }
}

// Sign combinators.

/// Enumerate the nine component sign pairs and determine when their signs alone fix
/// the sign of a sum.
#[test]
fn same_sheet_signs_add_like_signed_magnitudes() {
    for first in SIGNS {
        for second in SIGNS {
            let expected = match (signum(first), signum(second)) {
                (0, s) | (s, 0) => Some(s),
                (a, b) if a == b => Some(a),
                // A positive and a negative term can sum to any sign.
                _ => None,
            };
            assert_eq!(
                same_positive_root_sheet_signs(first, second).map(signum),
                expected,
                "{first:?} + {second:?}"
            );
        }
    }
}

/// Check how resource failures, unsupported inputs and predicate blockers
/// survive composition in both operand orders.
#[test]
fn combined_uncertainty_preserves_resource_failures_before_other_reasons() {
    use UncertaintyReason as R;
    let decided = Classification::Decided(RealSign::Positive);
    let u = Classification::<RealSign>::Uncertain;
    for (first, second, expected) in [
        (u(R::BudgetExhausted), decided, R::BudgetExhausted),
        (decided, u(R::BudgetExhausted), R::BudgetExhausted),
        (u(R::Unsupported), u(R::BudgetExhausted), R::BudgetExhausted),
        (
            u(R::StorageUnavailable),
            u(R::BudgetExhausted),
            R::BudgetExhausted,
        ),
        (
            u(R::Unsupported),
            u(R::StorageUnavailable),
            R::StorageUnavailable,
        ),
        (
            u(R::StorageUnavailable),
            u(R::Unsupported),
            R::StorageUnavailable,
        ),
        (
            u(R::RealSign),
            u(R::StorageUnavailable),
            R::StorageUnavailable,
        ),
        (u(R::Unsupported), u(R::Predicate), R::Unsupported),
        (u(R::Predicate), u(R::Unsupported), R::Unsupported),
        (u(R::RealSign), u(R::Predicate), R::RealSign),
        (decided, u(R::Boundary), R::Boundary),
        (u(R::Ordering), decided, R::Ordering),
        (decided, decided, R::Predicate),
    ] {
        assert_eq!(combined_sign_uncertainty(&first, &second), expected);
    }
}

/// Compare decisions from the component signs and squared magnitudes with exact
/// scalar signs on a finite integer grid.
#[test]
fn positive_root_sum_components_match_certified_signs_of_a_plus_b_sqrt_s() {
    // Every A + B*sqrt(S) over a small exact grid with S > 0, the documented
    // domain, against hyperreal's sign.
    for a in -3..=3 {
        for b in -3..=3 {
            for s in [1, 2, 4, 9] {
                let rational = certified_sign(&int(a));
                let radical = certified_sign(&int(b));
                let magnitude = certified_sign(&int(a * a - b * b * s));
                let expected = certified_sign(&(int(a) + int(b) * sqrt(s)));
                assert_eq!(
                    positive_root_sum_sign_from_components(
                        Classification::Decided(rational),
                        Classification::Decided(radical),
                        Classification::Decided(magnitude),
                    ),
                    Classification::Decided(expected),
                    "{a} + {b}*sqrt({s})"
                );
            }
        }
    }
    let undecided = Classification::Uncertain(UncertaintyReason::RealSign);
    assert_eq!(
        positive_root_sum_sign_from_components(
            undecided,
            Classification::Decided(RealSign::Positive),
            Classification::Decided(RealSign::Zero),
        ),
        undecided
    );
    assert_eq!(
        positive_root_sum_sign_from_components(
            Classification::Decided(RealSign::Positive),
            Classification::Decided(RealSign::Negative),
            Classification::Uncertain(UncertaintyReason::Predicate),
        ),
        Classification::Uncertain(UncertaintyReason::Predicate)
    );
}

/// Certify a sign only when the whole test interval has it, including a singleton at
/// zero.
#[test]
fn strict_interval_signs_require_the_whole_interval() {
    let interval = |lower: Real, upper: Real| RealInterval { lower, upper };
    assert_eq!(
        dense_strict_interval_sign(&interval(int(-3), q(-1, 7))),
        Some(RealSign::Negative)
    );
    assert_eq!(
        dense_strict_interval_sign(&interval(q(1, 9), sqrt(2))),
        Some(RealSign::Positive)
    );
    assert_eq!(
        dense_strict_interval_sign(&interval(Real::zero(), Real::zero())),
        Some(RealSign::Zero)
    );
    for (lower, upper) in [
        (int(-1), int(1)),
        (Real::zero(), int(1)),
        (int(-1), Real::zero()),
        (unknown_zero(), unknown_zero()),
    ] {
        assert_eq!(dense_strict_interval_sign(&interval(lower, upper)), None);
    }
}

// Policy signs and orders of represented values.

/// Count receipts for certified, undecided and policy-qualified signs of represented
/// roots.
#[test]
fn policy_signs_consume_approximation_only_when_strict_signs_fail() {
    for mode in [
        Mode::Strict,
        Mode::Approximate,
        Mode::StrictPassOfApproximate,
    ] {
        let policy = Policy::new(mode);
        assert_eq!(
            represented_policy_sign(&sqrt2(), &policy),
            Classification::Decided(RealSign::Positive)
        );
        assert_eq!(
            represented_policy_sign(&negative_sqrt2(), &policy),
            Classification::Decided(RealSign::Negative)
        );
        assert_eq!(policy.observed.get(), 0);
    }

    // sin(1)^2 + cos(1)^2 - 1 is exactly zero, but not provably so.
    let zero = exact(&unknown_zero());
    for mode in [Mode::Strict, Mode::StrictPassOfApproximate] {
        let policy = Policy::new(mode);
        assert_eq!(
            represented_policy_sign(&zero, &policy),
            Classification::Uncertain(UncertaintyReason::Predicate)
        );
        assert_eq!(policy.observed.get(), 0);
    }
    let policy = Policy::new(Mode::Approximate);
    assert_eq!(
        represented_policy_sign(&zero, &policy),
        Classification::Decided(RealSign::Zero)
    );
    assert_eq!(policy.observed.get(), 1);

    // Invalid evidence is never decided, even approximately.
    let policy = Policy::new(Mode::Approximate);
    assert_eq!(
        represented_policy_sign(&non_unit_root(), &policy),
        Classification::Uncertain(UncertaintyReason::Predicate)
    );
    assert_eq!(policy.observed.get(), 0);
}

/// A stale positive enclosure for a negative point cannot certify a sign or
/// authorize an approximate decision in any of the three evaluation modes.
#[test]
fn stale_point_bounds_never_consume_a_sign_receipt() {
    let mut stale = exact(&int(-1));
    stale.interval.lower = int(1);
    stale.interval.upper = int(2);
    for mode in [
        Mode::Strict,
        Mode::Approximate,
        Mode::StrictPassOfApproximate,
    ] {
        let policy = Policy::new(mode);
        assert_eq!(
            represented_policy_sign(&stale, &policy),
            Classification::Uncertain(UncertaintyReason::Predicate)
        );
        assert_eq!(policy.observed.get(), 0);
    }
}

/// Compare √2 with exact scalars and exercise strict and approximate comparisons
/// against an unproved zero.
#[test]
fn orders_against_exact_reals() {
    let policy = Policy::new(Mode::Strict);
    assert_eq!(
        represented_order_to_real(&sqrt2(), &int(1), &policy),
        Classification::Decided(Ordering::Greater)
    );
    assert_eq!(
        represented_order_to_real(&sqrt2(), &q(3, 2), &policy),
        Classification::Decided(Ordering::Less)
    );
    assert_eq!(
        represented_order_to_real(&exact(&int(2)), &int(2), &policy),
        Classification::Decided(Ordering::Equal)
    );
    assert_eq!(
        represented_order_to_real(&sqrt2(), &sqrt(2), &policy),
        Classification::Decided(Ordering::Equal)
    );
    assert_eq!(policy.observed.get(), 0);

    // u = 0 exactly, but STRICT cannot order u against zero.
    for (value, target) in [
        (exact(&unknown_zero()), Real::zero()),
        (exact(&Real::zero()), unknown_zero()),
    ] {
        let strict = Policy::new(Mode::Strict);
        assert_eq!(
            represented_order_to_real(&value, &target, &strict),
            Classification::Uncertain(UncertaintyReason::Predicate)
        );
        let approximate = Policy::new(Mode::Approximate);
        assert_eq!(
            represented_order_to_real(&value, &target, &approximate),
            Classification::Decided(Ordering::Equal)
        );
        assert_eq!(approximate.observed.get(), 1);
    }

    assert_eq!(
        represented_order_to_real(&non_unit_root(), &int(1), &Policy::new(Mode::Approximate)),
        Classification::Uncertain(UncertaintyReason::Unsupported)
    );
}

// Dense tuple signs by refinement.

/// The image used for promotion must represent the same polynomial as the
/// interval sign test. The selected root of x²−2 has zero residual.
#[test]
fn refinement_contract_rejects_an_unrelated_image_and_missing_axes() {
    let polynomial = on_axis(1, 0, ints(&[-2, 0, 1]));
    let wrong_image = tensor(&[3, 1], ints(&[1, 0, 0]));
    let value = dense_tensor_with_output_axis(&polynomial).unwrap();
    for mode in [
        Mode::Strict,
        Mode::StrictPassOfApproximate,
        Mode::Approximate,
    ] {
        let policy = Policy::new(mode);
        for (image, sources) in [(&wrong_image, vec![sqrt2()]), (&value, vec![])] {
            assert_eq!(
                dense_tuple_sign_by_refinement(&polynomial, image, &sources, &policy),
                Classification::Uncertain(UncertaintyReason::Unsupported)
            );
            assert_eq!(policy.observed.get(), 0);
        }
    }
}

/// A denied promotion or source refinement must not publish a sign or consume
/// the 512-step equality terminal. Both signs and receipts recover on retry.
#[test]
fn refinement_contract_preserves_exhaustion_and_retry() {
    use hypersolve::work_budget::{self, WorkBudget};
    let polynomial = on_axis(1, 0, ints(&[-2, 0, 1]));
    let value = dense_tensor_with_output_axis(&polynomial).unwrap();
    let sources = [sqrt2()];
    for mode in [
        Mode::Strict,
        Mode::StrictPassOfApproximate,
        Mode::Approximate,
    ] {
        let policy = Policy::new(mode);
        let denied = work_budget::with_budget(WorkBudget::ZERO, || {
            assert_eq!(
                dense_tuple_sign_by_refinement(&polynomial, &value, &sources, &policy),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert!(denied.result.is_err());
        assert_eq!(policy.observed.get(), 0);
    }
    assert_eq!(
        dense_tuple_sign_by_refinement(&polynomial, &value, &sources, &Policy::new(Mode::Strict)),
        Classification::Decided(RealSign::Zero)
    );
}

/// At a fixed x=√2, x²−2±2⁻¹⁰⁰x has a certified nonzero sign once the
/// dyadic input enclosures narrow. This also holds in the preliminary strict pass.
#[test]
fn refinement_contract_tries_finer_precision_at_a_fixed_source() {
    let sources = [exact(&sqrt(2))];
    for sign in [-1, 1] {
        let coefficient = int(sign) * int(2).powi_i64(-100).unwrap();
        let polynomial = on_axis(1, 0, vec![int(-2), coefficient, int(1)]);
        let value = dense_tensor_with_output_axis(&polynomial).unwrap();
        for mode in [
            Mode::StrictPassOfApproximate,
            Mode::Strict,
            Mode::Approximate,
        ] {
            let policy = Policy::new(mode);
            assert_eq!(
                dense_tuple_sign_by_refinement(&polynomial, &value, &sources, &policy),
                Classification::Decided(if sign < 0 {
                    RealSign::Negative
                } else {
                    RealSign::Positive
                })
            );
            assert_eq!(policy.observed.get(), 0);
        }
    }
}

/// STRICT can substitute a fixed algebraic point when the interval still
/// straddles zero at 512 bits. Here the residual is exactly 2⁻⁷⁵⁰√2.
#[test]
fn refinement_contract_strict_keeps_the_fixed_point_beyond_512_bits() {
    let polynomial = on_axis(1, 0, vec![int(-2), int(2).powi_i64(-750).unwrap(), int(1)]);
    let value = dense_tensor_with_output_axis(&polynomial).unwrap();
    let policy = Policy::new(Mode::Strict);
    assert_eq!(
        dense_tuple_sign_by_refinement(&polynomial, &value, &[exact(&sqrt(2))], &policy),
        Classification::Decided(RealSign::Positive)
    );
    assert_eq!(policy.observed.get(), 0);
}

/// At x = √2 the residual x² − 2 ± 2⁻⁷⁵⁰x has the sign of its
/// linear term. A 512-step zero receipt cannot settle the next strict call.
#[test]
fn refinement_terminal_zero_does_not_replace_a_nonzero_sign() {
    let sources = [exact(&sqrt(2))];
    let tiny = int(2).powi_i64(-750).unwrap();
    for (coefficient, sign) in [(-&tiny, RealSign::Negative), (tiny, RealSign::Positive)] {
        let polynomial = on_axis(1, 0, vec![int(-2), coefficient, int(1)]);
        let image = dense_tensor_with_output_axis(&polynomial).unwrap();
        for (mode, expected, receipts) in [
            (
                Mode::StrictPassOfApproximate,
                Classification::Uncertain(UncertaintyReason::Predicate),
                0,
            ),
            (
                Mode::Approximate,
                Classification::Decided(RealSign::Zero),
                1,
            ),
            (Mode::Strict, Classification::Decided(sign), 0),
        ] {
            let policy = Policy::new(mode);
            assert_eq!(
                dense_tuple_sign_by_refinement(&polynomial, &image, &sources, &policy),
                expected
            );
            assert_eq!(policy.observed.get(), receipts);
        }
    }
}

/// Check one- and two-source polynomial signs, including exact zeros and an
/// approximate policy with no consumed terminal.
#[test]
fn tuple_signs_by_refinement_decide_strict_signs_and_zeroes() {
    let strict = Policy::new(Mode::Strict);
    let sign = |polynomial: &DenseTensorPolynomial,
                sources: &[AlgebraicRootRepresentation],
                policy: &Policy| {
        dense_tuple_sign_by_refinement(
            polynomial,
            &dense_tensor_with_output_axis(polynomial).unwrap(),
            sources,
            policy,
        )
    };
    // sqrt(2) - 1 > 0 once the isolator excludes 1.
    assert_eq!(
        sign(&linear(-1, 1), &[sqrt2()], &strict),
        Classification::Decided(RealSign::Positive)
    );
    assert_eq!(
        sign(&linear(2, -1), &[cbrt2()], &strict),
        Classification::Decided(RealSign::Positive)
    );
    // sqrt(2)^2 - 2 = 0 at one source.
    let square_minus_two = on_axis(1, 0, ints(&[-2, 0, 1]));
    assert_eq!(
        sign(&square_minus_two, &[sqrt2()], &strict),
        Classification::Decided(RealSign::Zero)
    );
    // x^2 y^2 - 6 = 0 at (sqrt(2), sqrt(3)).
    let mut coefficients = ints(&[0; 9]);
    coefficients[0] = int(-6);
    coefficients[8] = int(1);
    assert_eq!(
        sign(&tensor(&[3, 3], coefficients), &[sqrt2(), sqrt3()], &strict),
        Classification::Decided(RealSign::Zero)
    );
    // x*y - 2 = sqrt(6) - 2 > 0 and 2 - x*y < 0.
    assert_eq!(
        sign(
            &tensor(&[2, 2], ints(&[-2, 0, 0, 1])),
            &[sqrt2(), sqrt3()],
            &strict
        ),
        Classification::Decided(RealSign::Positive)
    );
    assert_eq!(
        sign(
            &tensor(&[2, 2], ints(&[2, 0, 0, -1])),
            &[sqrt2(), sqrt3()],
            &strict
        ),
        Classification::Decided(RealSign::Negative)
    );
    assert_eq!(strict.observed.get(), 0);

    // Selecting the approximate policy does not qualify a certified sign.
    let approximate = Policy::new(Mode::Approximate);
    assert_eq!(
        sign(&linear(-1, 1), &[sqrt2()], &approximate),
        Classification::Decided(RealSign::Positive)
    );
    assert_eq!(approximate.observed.get(), 0);
}

/// Distinguish a consumed zero-sign approximation from uncertainty inside the
/// preliminary strict pass.
#[test]
fn tuple_signs_by_refinement_stop_at_the_approximate_terminal() {
    let square_minus_two = on_axis(1, 0, ints(&[-2, 0, 1]));
    let value = dense_tensor_with_output_axis(&square_minus_two).unwrap();
    let sources = [sqrt2()];

    // The approximate operation consumes its terminal for the exact zero.
    let approximate = Policy::new(Mode::Approximate);
    assert_eq!(
        dense_tuple_sign_by_refinement(&square_minus_two, &value, &sources, &approximate),
        Classification::Decided(RealSign::Zero)
    );
    assert_eq!(approximate.observed.get(), 1);

    // Its preliminary strict pass leaves the sign undecided for the replay.
    let strict_pass = Policy::new(Mode::StrictPassOfApproximate);
    assert_eq!(
        dense_tuple_sign_by_refinement(&square_minus_two, &value, &sources, &strict_pass),
        Classification::Uncertain(UncertaintyReason::Predicate)
    );
    assert_eq!(strict_pass.observed.get(), 0);
}

/// Check the terminal and receipt for a point whose exact trigonometric zero has no
/// strict sign proof.
#[test]
fn tuple_signs_at_unrefinable_exact_sources() {
    // The exact source u = 0 cannot be refined, and its sign is not provable.
    let sources = [exact(&unknown_zero())];
    let identity = x();
    let value = dense_tensor_with_output_axis(&identity).unwrap();
    for mode in [Mode::Strict, Mode::StrictPassOfApproximate] {
        let policy = Policy::new(mode);
        assert!(
            dense_tuple_sign_by_refinement(&identity, &value, &sources, &policy).is_uncertain()
        );
        assert_eq!(policy.observed.get(), 0);
    }
    let approximate = Policy::new(Mode::Approximate);
    assert_eq!(
        dense_tuple_sign_by_refinement(&identity, &value, &sources, &approximate),
        Classification::Decided(RealSign::Zero)
    );
    assert_eq!(approximate.observed.get(), 1);
}

// Dense polynomial tuple signs through a selected-algebra context.

/// Both entry points preserve a one-root authority's resource refusal. An
/// already exhausted operation also stops before a constant-zero shortcut.
#[test]
fn tuple_authority_resource_refusals_are_terminal() {
    use hypersolve::work_budget::{self, WorkBudget, WorkKind};
    let sources = [sqrt2()];
    for reason in [
        UncertaintyReason::BudgetExhausted,
        UncertaintyReason::StorageUnavailable,
    ] {
        let context = Context::new(Mode::Approximate, Authority::Refuse(reason), false);
        assert_eq!(
            dense_polynomial_tuple_sign(&x(), &sources, &context).unwrap(),
            Classification::Uncertain(reason)
        );
        assert_eq!(
            dense_polynomial_tuple_sign_owned(x(), &sources, &context).unwrap(),
            Classification::Uncertain(reason)
        );
        assert_eq!(context.authority_calls.get(), 2);
        assert_eq!(context.policy.observed.get(), 0);
    }
    let context = Context::strict();
    let denied = work_budget::with_budget(WorkBudget::ZERO, || {
        assert!(work_budget::consume(WorkKind::RootRefinement, 1).is_err());
        assert_eq!(
            dense_polynomial_tuple_sign(&c(0), &sources, &context).unwrap(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
    assert_eq!(
        dense_polynomial_tuple_sign(&c(0), &sources, &context).unwrap(),
        Classification::Decided(RealSign::Zero)
    );
}

/// Verify modular reduction, equal-root axis collapse, point substitution and typed
/// shape or coefficient failures.
#[test]
fn tuple_signs_reduce_collapse_and_substitute_before_refinement() {
    let context = Context::strict();
    // x^2 - 2 reduces to zero modulo the defining polynomial of sqrt(2).
    assert_eq!(
        dense_polynomial_tuple_sign(&on_axis(1, 0, ints(&[-2, 0, 1])), &[sqrt2()], &context),
        Ok(Classification::Decided(RealSign::Zero))
    );
    // x - y collapses to zero for two representations of sqrt(2).
    assert_eq!(
        dense_polynomial_tuple_sign(
            &tensor(&[2, 2], ints(&[0, -1, 1, 0])),
            &[sqrt2(), sqrt2_from_cubic()],
            &context
        ),
        Ok(Classification::Decided(RealSign::Zero))
    );
    // Neither zero needed the one-root authority.
    assert_eq!(context.authority_calls.get(), 0);
    // x*y - 2 = sqrt(6) - 2 > 0 and x - y = sqrt(2) - cbrt(2) > 0.
    assert_eq!(
        dense_polynomial_tuple_sign(
            &tensor(&[2, 2], ints(&[-2, 0, 0, 1])),
            &[sqrt2(), sqrt3()],
            &context
        ),
        Ok(Classification::Decided(RealSign::Positive))
    );
    assert_eq!(
        dense_polynomial_tuple_sign_owned(
            tensor(&[2, 2], ints(&[0, -1, 1, 0])),
            &[sqrt2(), cbrt2()],
            &context
        ),
        Ok(Classification::Decided(RealSign::Positive))
    );

    // An exact point source is substituted: x*y - 4 at (sqrt(2), 3) is
    // 3*sqrt(2) - 4 > 0, its negation is negative, and x*y - 3x vanishes.
    let point = [sqrt2(), exact(&int(3))];
    for (coefficients, expected) in [
        ([-4, 0, 0, 1], RealSign::Positive),
        ([4, 0, 0, -1], RealSign::Negative),
        ([0, 0, -3, 1], RealSign::Zero),
    ] {
        assert_eq!(
            dense_polynomial_tuple_sign(&tensor(&[2, 2], ints(&coefficients)), &point, &context),
            Ok(Classification::Decided(expected)),
            "{coefficients:?}"
        );
    }

    // A coefficient that is exactly zero but not provably so.
    assert_eq!(
        dense_polynomial_tuple_sign(&constant(1, unknown_zero()), &[sqrt2()], &context),
        Ok(Classification::Uncertain(UncertaintyReason::RealSign))
    );
    // One axis per source is required.
    assert_eq!(
        dense_polynomial_tuple_sign(&tensor(&[2, 2], ints(&[0, 1, 1, 0])), &[sqrt2()], &context),
        Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
    );
}

/// Count delegated signs and distinguish an unbounded fallback from a bounded
/// deferral or a typed authority error.
#[test]
fn one_source_tuple_signs_consult_the_context_authority() {
    // sqrt(2) - 1 > 0; the deferring authority leaves it to refinement.
    let deferring = Context::strict();
    assert_eq!(
        dense_polynomial_tuple_sign(&linear(-1, 1), &[sqrt2()], &deferring),
        Ok(Classification::Decided(RealSign::Positive))
    );
    assert_eq!(deferring.authority_calls.get(), 1);

    // Inside a bounded exact pass the authority's uncertainty is final.
    let bounded = Context::new(Mode::Strict, Authority::Defer, true);
    assert_eq!(
        dense_polynomial_tuple_sign(&linear(-1, 1), &[sqrt2()], &bounded),
        Ok(Classification::Uncertain(UncertaintyReason::Predicate))
    );
    assert_eq!(bounded.authority_calls.get(), 1);

    // A failing authority's typed error survives.
    let failing = Context::new(Mode::Strict, Authority::Fail, false);
    assert_eq!(
        dense_polynomial_tuple_sign(&linear(-1, 1), &[sqrt2()], &failing),
        Err(ContextError::Authority)
    );
}

// Signs of A + B*sqrt(S).

/// Compare single-radical tensor signs with closed forms at √2, including a source-
/// dependent radicand.
#[test]
fn positive_square_root_sums_match_certified_closed_form_signs() {
    let context = Context::strict();
    let sources = [sqrt2()];
    for a0 in -2..=2 {
        for a1 in -1..=1 {
            for b in -1..=1 {
                for s in [1, 2, 3, 8] {
                    let expected =
                        certified_sign(&(int(a0) + int(a1) * sqrt(2) + int(b) * sqrt(s)));
                    assert_eq!(
                        dense_positive_square_root_sum_sign(
                            &linear(a0, a1),
                            &c(b),
                            &c(s),
                            &sources,
                            &context
                        ),
                        Ok(Classification::Decided(expected)),
                        "{a0} + {a1}*sqrt(2) + {b}*sqrt({s})"
                    );
                }
            }
        }
    }
    // A radicand polynomial in the source: sqrt(x^2 + 1) - x = sqrt(3) - sqrt(2).
    assert_eq!(
        dense_positive_square_root_sum_sign(
            &linear(0, -1),
            &c(1),
            &on_axis(1, 0, ints(&[1, 0, 1])),
            &sources,
            &context
        ),
        Ok(Classification::Decided(RealSign::Positive))
    );
}

/// Preserve shape, strict-sign and authority failures when evaluating a positive
/// radical sum.
#[test]
fn positive_square_root_sums_report_blockers() {
    let context = Context::strict();
    // Wrong rank.
    assert_eq!(
        dense_positive_square_root_sum_sign(
            &tensor(&[2, 1], ints(&[0, 1])),
            &c(1),
            &c(2),
            &[sqrt2()],
            &context
        ),
        Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
    );
    // u + 0*sqrt(1) with u = 0 exactly but not provably so.
    assert_eq!(
        dense_positive_square_root_sum_sign(
            &constant(1, unknown_zero()),
            &c(0),
            &c(1),
            &[sqrt2()],
            &context
        ),
        Ok(Classification::Uncertain(UncertaintyReason::RealSign))
    );
    // (x - 1) + sqrt(2): the failing authority is consulted for x - 1.
    let failing = Context::new(Mode::Strict, Authority::Fail, false);
    assert_eq!(
        dense_positive_square_root_sum_sign(&linear(-1, 1), &c(1), &c(2), &[sqrt2()], &failing),
        Err(ContextError::Authority)
    );
}

// Signs of rational + first*sqrt(A) + second*sqrt(B) + product*sqrt(A*B).

/// Check both radical orders and dependent radicals in a grid of exact signed four-
/// term sums.
#[test]
fn two_square_root_sums_match_certified_closed_form_signs() {
    let context = Context::strict();
    let sources = [sqrt2()];
    for (a, b) in [(2, 3), (3, 2), (2, 8)] {
        for r0 in -1..=1 {
            for r1 in -1..=1 {
                for f in [-1, 1] {
                    for s in [-1, 1] {
                        for p in -1..=1 {
                            let expected = certified_sign(
                                &(int(r0)
                                    + int(r1) * sqrt(2)
                                    + int(f) * sqrt(a)
                                    + int(s) * sqrt(b)
                                    + int(p) * sqrt(a) * sqrt(b)),
                            );
                            let expression = two_root(linear(r0, r1), c(f), c(s), c(p));
                            assert_eq!(
                                dense_two_positive_square_root_sum_sign(
                                    &expression,
                                    &c(a),
                                    &c(b),
                                    &sources,
                                    &context
                                ),
                                Ok(Classification::Decided(expected)),
                                "{r0} + {r1}*sqrt(2) + {f}*sqrt({a}) + {s}*sqrt({b}) + {p}*sqrt({a}*{b})"
                            );
                        }
                    }
                }
            }
        }
    }
}

/// Inputs `u + v*sqrt(B)`, `u = r + f*sqrt(A)` and `v = s + p*sqrt(A)` at
/// `x = sqrt(2)`, each with its exact value. Some choice of radical signs
/// gives zero in every case. Other sheets can have a strictly positive value.
fn projected_zero_cases() -> Vec<(
    &'static str,
    TwoSquareRootExpression<DenseTensorPolynomial>,
    DenseTensorPolynomial,
    DenseTensorPolynomial,
    Real,
)> {
    let half_three_minus_two_x = on_axis(1, 0, vec![q(3, 2), int(-1)]);
    vec![
        // sqrt(2) + sqrt(2): the conjugate sqrt(2) - sqrt(2) vanishes.
        (
            "agreeing terms",
            two_root(x(), c(0), c(1), c(0)),
            c(1),
            c(2),
            int(2) * sqrt(2),
        ),
        // (1 + sqrt(2)) - sqrt(2)*sqrt((3 - 2 sqrt(2))/2) = 2.
        (
            "positive norm",
            two_root(c(1), c(1), c(0), c(-1)),
            c(2),
            half_three_minus_two_x,
            int(2),
        ),
        // (1 - sqrt(2)) + sqrt(3 + 2 sqrt(2)) = 2.
        (
            "negative norm",
            two_root(c(1), c(-1), c(1), c(0)),
            c(2),
            linear(3, 2),
            int(2),
        ),
        // (1 + sqrt(2)) - sqrt(3 + 2 sqrt(2)) = 0.
        (
            "cancelling terms",
            two_root(c(1), c(1), c(-1), c(0)),
            c(2),
            linear(3, 2),
            Real::zero(),
        ),
        // sqrt(2) - sqrt(2) = 0.
        (
            "zero norm",
            two_root(x(), c(0), c(-1), c(0)),
            c(1),
            c(2),
            Real::zero(),
        ),
    ]
}

/// Require the correct authored sign when a conjugate makes the projected norm
/// vanish.
#[test]
fn two_square_root_sums_select_the_authored_sheet() {
    let context = Context::strict();
    for (label, expression, first, second, value) in projected_zero_cases() {
        // Independently form the complete conjugate norm in the coefficient ring.
        // This establishes the premise required by the projected-sheet entry point.
        let norm = expression
            .second_norm(&first, &second)
            .unwrap()
            .projection(&first)
            .unwrap();
        assert_eq!(
            dense_polynomial_tuple_sign(&norm, &[sqrt2()], &context),
            Ok(Classification::Decided(RealSign::Zero)),
            "{label} norm"
        );
        let expected = certified_sign(&value);
        assert_eq!(
            dense_two_positive_square_root_sum_sign(
                &expression,
                &first,
                &second,
                &[sqrt2()],
                &context
            ),
            Ok(Classification::Decided(expected)),
            "{label}"
        );
        assert_eq!(
            dense_two_positive_square_root_sum_sign_at_projected_zero(
                &expression,
                &first,
                &second,
                &[sqrt2()],
                &context
            ),
            Ok(Classification::Decided(expected)),
            "{label} at a projected zero"
        );
    }
}

/// The same polynomial x²−2 vanishes at either √2 conjugate. A single radical
/// with that radicand drops out, while a negative selected radicand has no real sign.
#[test]
fn one_radical_sign_verifies_the_domain_before_using_component_signs() {
    let zero_at_source = on_axis(1, 0, ints(&[-2, 0, 1]));
    for mode in [Mode::Strict, Mode::Approximate] {
        let ctx = Context::new(mode, Authority::Defer, false);
        for coefficient in [-1, 1] {
            assert_eq!(
                dense_positive_square_root_sum_sign(
                    &c(0),
                    &c(coefficient),
                    &zero_at_source,
                    &[sqrt2()],
                    &ctx
                ),
                Ok(Classification::Decided(RealSign::Zero))
            );
        }
        for coefficient in [0, 1] {
            assert_eq!(
                dense_positive_square_root_sum_sign(
                    &c(1),
                    &c(coefficient),
                    &x(),
                    &[negative_sqrt2()],
                    &ctx
                ),
                Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
            );
        }
        assert_eq!(ctx.policy.observed.get(), 0);
    }
}

/// Direct and projected signs both validate the two real sheets, even if a
/// zero coefficient or the other zero radicand would erase the offending term.
#[test]
fn two_radical_signs_validate_both_sheets_before_collapsing_a_term() {
    let ctx = Context::strict();
    let product = two_root(c(0), c(0), c(0), c(1));
    for sign in [
        dense_two_positive_square_root_sum_sign,
        dense_two_positive_square_root_sum_sign_at_projected_zero,
    ] {
        for (first, second) in [(0, 2), (2, 0), (0, 0)] {
            assert_eq!(
                sign(&product, &c(first), &c(second), &[sqrt2()], &ctx),
                Ok(Classification::Decided(RealSign::Zero))
            );
        }
        for (first, second) in [(0, -1), (-1, 0)] {
            assert_eq!(
                sign(&product, &c(first), &c(second), &[sqrt2()], &ctx),
                Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
            );
        }
        let all_zero = two_root(c(0), c(0), c(0), c(0));
        assert_eq!(
            sign(&all_zero, &c(1), &c(1), &[non_unit_root()], &ctx),
            Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
        );
        // The opposite sheet vanishes, while the selected value is 1 + √1 = 2.
        for (expr, first, second) in [
            (two_root(c(1), c(0), c(1), c(0)), 0, 1),
            (two_root(c(1), c(1), c(0), c(0)), 1, 0),
        ] {
            assert_eq!(
                sign(&expr, &c(first), &c(second), &[sqrt2()], &ctx),
                Ok(Classification::Decided(RealSign::Positive))
            );
        }
    }
}

/// A bounded exact pass that cannot separate the radicand must propagate its
/// blocker through a same-sign shortcut. Retry outside that pass on the same data.
#[test]
fn radical_domains_require_strict_evidence_and_preserve_retry() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
    let ctx = Context::new(Mode::Approximate, Authority::Defer, true);
    let sources = [sqrt2()];
    // The source box [1,2] straddles 3/2. At its selected root, 3−2√2 > 0.
    let speed = linear(3, -2);
    let sign = |policy: &Context| {
        dense_positive_square_root_sum_sign(&c(1), &c(1), &speed, &sources, policy).unwrap()
    };
    assert_eq!(
        sign(&ctx),
        Classification::Uncertain(UncertaintyReason::Predicate)
    );
    assert_eq!(ctx.policy.observed.get(), 0);

    let denied = with_budget(WorkBudget::ZERO, || {
        assert!(consume(WorkKind::RootRefinement, 1).is_err());
        assert_eq!(
            sign(&ctx),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
    assert_eq!(
        sign(&Context::strict()),
        Classification::Decided(RealSign::Positive)
    );
}

/// The free-axis projection of √t retains the event t=0. On source axes a
/// remainder may instead vanish only at the selected root of a reducible equation.
#[test]
fn radical_projection_and_tuple_reduction_preserve_their_distinct_axes() {
    let generator = TwoSquareRootExpression::from_first_radical(c(1)).unwrap();
    let projection = generator.projection(&x(), &c(1), &[]).unwrap();
    assert_eq!(projection.coefficients(), &ints(&[0, -1]));
    let source = root(&[2, -3, 1], q(1, 2), q(3, 2));
    let expression = TwoSquareRootExpression::from_rational(linear(-1, 1)).unwrap();
    let reduced = expression
        .reduced_at_source_tuple(std::slice::from_ref(&source))
        .unwrap();
    assert_eq!(reduced.rational.coefficients(), &ints(&[-1, 1]));
    assert!(!reduced.is_stored_zero());
    assert_eq!(
        dense_polynomial_tuple_sign(&reduced.rational, &[source], &Context::strict()),
        Ok(Classification::Decided(RealSign::Zero))
    );
}

/// Reduce x² − 2 on the selected √2 before deciding its projected-zero sign.
#[test]
fn projected_zero_signs_with_at_most_one_component_are_zero() {
    let context = Context::strict();
    // x^2 - 2 reduces to the zero polynomial.
    let expression = two_root(on_axis(1, 0, ints(&[-2, 0, 1])), c(0), c(0), c(0));
    assert_eq!(
        dense_two_positive_square_root_sum_sign_at_projected_zero(
            &expression,
            &c(2),
            &c(3),
            &[sqrt2()],
            &context
        ),
        Ok(Classification::Decided(RealSign::Zero))
    );
}

/// Exercise bad tensor rank and unresolved retained or radical terms in direct and
/// projected evaluations.
#[test]
fn two_square_root_sums_report_blockers() {
    let context = Context::strict();
    let wrong_rank = two_root(tensor(&[2, 1], ints(&[0, 1])), c(0), c(0), c(0));
    assert_eq!(
        dense_two_positive_square_root_sum_sign(&wrong_rank, &c(2), &c(3), &[sqrt2()], &context),
        Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
    );
    assert_eq!(
        dense_two_positive_square_root_sum_sign_at_projected_zero(
            &wrong_rank,
            &c(2),
            &c(3),
            &[sqrt2()],
            &context
        ),
        Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
    );
    // (x + u) - sqrt(2) with u = 0 exactly but not provably so.
    let with_unknown = two_root(
        on_axis(1, 0, vec![unknown_zero(), int(1)]),
        c(0),
        c(-1),
        c(0),
    );
    assert_eq!(
        dense_two_positive_square_root_sum_sign_at_projected_zero(
            &with_unknown,
            &c(1),
            &c(2),
            &[sqrt2()],
            &context
        ),
        Ok(Classification::Uncertain(UncertaintyReason::RealSign))
    );
    // u + sqrt(0) with u = 0 exactly but not provably so.
    let unknown_rational = two_root(constant(1, unknown_zero()), c(0), c(1), c(0));
    assert_eq!(
        dense_two_positive_square_root_sum_sign_at_projected_zero(
            &unknown_rational,
            &c(1),
            &c(0),
            &[sqrt2()],
            &context
        ),
        Ok(Classification::Uncertain(UncertaintyReason::RealSign))
    );
    assert!(
        dense_two_positive_square_root_sum_sign(&with_unknown, &c(1), &c(2), &[sqrt2()], &context)
            .unwrap()
            .is_uncertain()
    );
    // (x - sqrt(2)) + u*sqrt(1) = u: the retained part is certified zero,
    // but the candidate u is not.
    let unknown_candidate = two_root(x(), c(-1), constant(1, unknown_zero()), c(0));
    assert_eq!(
        dense_two_positive_square_root_sum_sign_at_projected_zero(
            &unknown_candidate,
            &c(2),
            &c(1),
            &[sqrt2()],
            &context
        ),
        Ok(Classification::Uncertain(UncertaintyReason::RealSign))
    );
}

/// Propagate a failed one-root sign on either the retained or candidate part of a
/// two-radical expression.
#[test]
fn two_square_root_sums_propagate_authority_errors() {
    // Any nonzero one-source component consults the one-root authority.
    let failing = Context::new(Mode::Strict, Authority::Fail, false);
    let retained = two_root(linear(-1, 1), c(0), c(1), c(0));
    assert_eq!(
        dense_two_positive_square_root_sum_sign(&retained, &c(2), &c(3), &[sqrt2()], &failing),
        Err(ContextError::Authority)
    );
    assert_eq!(
        dense_two_positive_square_root_sum_sign_at_projected_zero(
            &retained,
            &c(2),
            &c(3),
            &[sqrt2()],
            &failing
        ),
        Err(ContextError::Authority)
    );
    // x^2 - 2 reduces to zero, so only the candidate x - 1 needs the authority.
    let candidate = two_root(on_axis(1, 0, ints(&[-2, 0, 1])), c(0), linear(-1, 1), c(0));
    assert_eq!(
        dense_two_positive_square_root_sum_sign(&candidate, &c(2), &c(3), &[sqrt2()], &failing),
        Err(ContextError::Authority)
    );
}

/// A refusal on a required component stops the one- or two-root decision at
/// that authority call. At x = √2 both x − √2 and (x − √2)√3 have zero norm.
#[test]
fn radical_signs_stop_at_the_first_component_resource_refusal() {
    let sources = [sqrt2()];
    let retained = two_root(x(), c(-1), c(0), c(0));
    let candidate = two_root(c(0), c(0), x(), c(-1));
    for reason in [
        UncertaintyReason::StorageUnavailable,
        UncertaintyReason::BudgetExhausted,
    ] {
        for mode in [Mode::Strict, Mode::Approximate] {
            let context = Context::new(mode, Authority::Refuse(reason), false);
            assert_eq!(
                dense_positive_square_root_sum_sign(&x(), &c(-1), &c(2), &sources, &context),
                Ok(Classification::Uncertain(reason))
            );
            assert_eq!(context.authority_calls.get(), 1);
            assert_eq!(context.policy.observed.get(), 0);
            for expression in [&retained, &candidate] {
                for sign in [
                    dense_two_positive_square_root_sum_sign,
                    dense_two_positive_square_root_sum_sign_at_projected_zero,
                ] {
                    let context = Context::new(mode, Authority::Refuse(reason), false);
                    assert_eq!(
                        sign(expression, &c(2), &c(3), &sources, &context),
                        Ok(Classification::Uncertain(reason))
                    );
                    assert_eq!(context.authority_calls.get(), 1);
                    assert_eq!(context.policy.observed.get(), 0);
                    assert_eq!(
                        sign(expression, &c(2), &c(3), &sources, &Context::strict()),
                        Ok(Classification::Decided(RealSign::Zero))
                    );
                }
            }
        }
    }
}

/// A precomputed norm can settle ordinary uncertainty about the smaller term.
/// Resource refusals from already attempted components retain the zip priority.
#[test]
fn radical_sign_components_keep_resource_refusals_on_either_term() {
    use Classification::{Decided, Uncertain};
    let plus = Decided(RealSign::Positive);
    let minus = Decided(RealSign::Negative);
    for reason in [
        UncertaintyReason::StorageUnavailable,
        UncertaintyReason::BudgetExhausted,
    ] {
        assert_eq!(
            positive_root_sum_sign_from_components(plus, Uncertain(reason), plus),
            Uncertain(reason)
        );
        assert_eq!(
            positive_root_sum_sign_from_components(Uncertain(reason), minus, minus),
            Uncertain(reason)
        );
        assert_eq!(
            positive_root_sum_sign_from_components(
                Uncertain(reason),
                plus,
                Uncertain(UncertaintyReason::Predicate)
            ),
            Uncertain(reason)
        );
    }
    assert_eq!(
        positive_root_sum_sign_from_components(
            Uncertain(UncertaintyReason::StorageUnavailable),
            plus,
            Uncertain(UncertaintyReason::BudgetExhausted)
        ),
        Uncertain(UncertaintyReason::BudgetExhausted)
    );
    assert_eq!(
        positive_root_sum_sign_from_components(plus, Uncertain(UncertaintyReason::RealSign), plus),
        plus
    );
}

/// Retain α³ − 2 over a reducible degree-five source. Its zero sign depends
/// on the selected real root and can reach the one-root authority.
fn reducible_cubic_root_coefficient() -> (
    recursive_quadratic_field::RecursiveQuadraticField,
    recursive_quadratic_field::RecursiveQuadraticValue,
) {
    use hypersolve::recursive_quadratic_field::{
        RecursiveQuadraticField, recursive_quadratic_rational_value,
    };
    // The real root of (x³ − 2)(x² + 1) satisfies x³ − 2 = 0.
    let source = root(&[-2, 0, -2, 1, 0, 1], int(1), int(2));
    let native = support::decided(RecursiveQuadraticField::base(vec![source], c(1), c(1))).unwrap();
    let leading = recursive_quadratic_rational_value(
        native.retained_base(),
        on_axis(1, 0, ints(&[-2, 0, 0, 1])),
    )
    .unwrap();
    (native, leading)
}

/// For h = α³ − 2 the norm of h − h√1 vanishes identically even before
/// evaluating h. Replaying the authored sheet must respect a refused sign
/// of h, including when a second projection could independently prove zero.
#[test]
fn projected_zero_components_preserve_the_first_refusal() {
    let (field, h) = reducible_cubic_root_coefficient();
    let extension = field.extension(field.constant(int(1)).unwrap()).unwrap();
    let value = extension
        .element(h.clone(), h.scale(&int(-1)).unwrap())
        .unwrap();
    for reason in [
        UncertaintyReason::StorageUnavailable,
        UncertaintyReason::BudgetExhausted,
    ] {
        let policy = Context::new(Mode::Strict, Authority::Refuse(reason), false);
        let result = value.sign_with_projected_zero_fallback(&policy).unwrap();
        assert_eq!(result, Classification::Uncertain(reason));
        assert_eq!(policy.authority_calls.get(), 1);
    }
    assert_eq!(
        value
            .sign_with_projected_zero_fallback(&Context::strict())
            .unwrap(),
        Classification::Decided(RealSign::Zero)
    );
}

/// Compare √1 with √(1 + α³ − 2) when the source authority refuses the
/// selected coefficient. Both kinds of join must stop before norm replay.
#[test]
fn generator_joins_preserve_a_refused_radicand_sign() {
    for foreign in [false, true] {
        let (target, h) = reducible_cubic_root_coefficient();
        let source = if foreign {
            reducible_cubic_root_coefficient().0
        } else {
            target.clone()
        };
        let existing = target
            .extension(target.constant(int(1)).unwrap().add(&h).unwrap())
            .unwrap();
        let generator = source.extension(source.constant(int(1)).unwrap()).unwrap();
        let join = |policy: &Context| {
            if foreign {
                recursive_quadratic_field::recursive_embed_foreign_field(
                    &generator,
                    vec![0],
                    existing.clone(),
                    policy,
                )
                .unwrap()
                .map(|result| result.unwrap().0.same_field(&existing))
            } else {
                existing
                    .joined_with(&generator, policy)
                    .unwrap()
                    .map(|result| result.unwrap().0.same_field(&existing))
            }
        };
        for reason in [
            UncertaintyReason::StorageUnavailable,
            UncertaintyReason::BudgetExhausted,
        ] {
            let policy = Context::new(Mode::Strict, Authority::Refuse(reason), false);
            assert_eq!(join(&policy), Classification::Uncertain(reason));
            assert_eq!(policy.authority_calls.get(), 1);
        }
        assert_eq!(join(&Context::strict()), Classification::Decided(true));
    }
}

/// The enclosure proves 5 + (α³ − 2)t positive for α and t in (1,2).
/// Trimming its leading coefficient for inversion consults the base authority.
/// A storage refusal there must survive the optional Bézout reduction.
#[test]
fn selected_quotient_preserves_a_refused_coefficient_inverse() {
    use hypersolve::selected_polynomial_field::SelectedPolynomialField;
    let (native, leading) = reducible_cubic_root_coefficient();
    let parent = SelectedPolynomialField::from_recursive(native).unwrap();
    let relation = [-2, 0, 0, 1].map(|i| parent.constant(int(i)).unwrap());
    let Classification::Decided(extension) = parent
        .select(relation.to_vec(), int(1), int(2), &Context::strict())
        .unwrap()
    else {
        panic!("one cube root of two in (1,2)");
    };
    let selected_leading = extension.import_recursive(&leading).unwrap();
    let one = extension.constant(int(1)).unwrap();
    let divisor = extension
        .generator()
        .unwrap()
        .multiply(&selected_leading)
        .unwrap()
        .add(&extension.constant(int(5)).unwrap())
        .unwrap();
    for reason in [
        UncertaintyReason::StorageUnavailable,
        UncertaintyReason::BudgetExhausted,
    ] {
        let approximate = Context::new(Mode::Approximate, Authority::Refuse(reason), false);
        assert_eq!(
            leading.sign(&approximate).unwrap(),
            Classification::Uncertain(reason)
        );
        // The strict counterpart refused. The approximate context has its own counter.
        assert_eq!(approximate.authority_calls.get(), 0);
        assert_eq!(approximate.policy.observed.get(), 0);
        let policy = Context::new(Mode::Strict, Authority::Refuse(reason), false);
        let inverse = one.divide(&divisor, &policy).unwrap();
        assert_eq!(policy.authority_calls.get(), 1);
        assert!(
            matches!(inverse, Classification::Uncertain(r) if r == reason),
            "{inverse:?}"
        );
    }
    let Classification::Decided(inverse) = one.divide(&divisor, &Context::strict()).unwrap() else {
        panic!("the inverse exists on the selected sheet");
    };
    // α³ = 2, so even before multiplying by the original divisor the inverse is 1/5.
    let scaled = inverse.scale(&int(5)).unwrap().subtract(&one).unwrap();
    assert_eq!(
        scaled.sign(&Context::strict()).unwrap(),
        Classification::Decided(RealSign::Zero)
    );
    let check = inverse.multiply(&divisor).unwrap().subtract(&one).unwrap();
    assert_eq!(
        check.sign(&Context::strict()).unwrap(),
        Classification::Decided(RealSign::Zero)
    );
}
