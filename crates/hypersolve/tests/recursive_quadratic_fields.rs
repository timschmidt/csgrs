//! Construction, arithmetic, embedding and join contracts of recursive
//! quadratic coefficient fields.
//!
//! Compare exact scalar witnesses with independent closed forms under
//! STRICT predicates. Check unwitnessed coordinates through defining
//! equations, isolators and generator identities. Check field ownership,
//! source provenance, sharing and refusal separately from value equality.

/// Shared source isolators, two-level tower and exact arithmetic oracles.
#[path = "support/recursive_quadratic.rs"]
#[allow(dead_code)]
mod support;

use triomphe::Arc;

use hyperreal::{Real, RealSign};
use hypersolve::classification::{Classification, UncertaintyReason};
use hypersolve::radical_expression::TwoSquareRootExpression;
use hypersolve::recursive_quadratic_field::*;
use hypersolve::{BivariatePolynomial, DenseTensorPolynomial};
use support::*;
include!("support/hidden_positive.rs");

/// Both speed tensors must have one dimension per source, including for the empty tuple.
#[test]
fn base_rejects_speed_polynomials_whose_rank_differs_from_the_tuple() {
    let one_axis = constant_tensor(1, real(2));
    let no_axis = constant_tensor(0, real(3));
    assert!(
        support::decided(RecursiveQuadraticField::base(
            Vec::new(),
            one_axis.clone(),
            no_axis.clone()
        ))
        .is_none()
    );
    assert!(
        support::decided(RecursiveQuadraticField::base(
            Vec::new(),
            no_axis.clone(),
            one_axis.clone()
        ))
        .is_none()
    );
    assert!(
        support::decided(RecursiveQuadraticField::base(
            vec![sqrt_two_root()],
            no_axis.clone(),
            one_axis.clone()
        ))
        .is_none()
    );
    let field = support::decided(RecursiveQuadraticField::base(
        vec![sqrt_two_root()],
        one_axis.clone(),
        one_axis,
    ))
    .expect("matching ranks");
    assert!(matches!(field, RecursiveQuadraticField::Base(_)));
}

/// Distinguish an explicit rational point, a compact quadratic witness and a cubic root retained only by its isolator.
#[test]
fn base_retains_exact_source_witnesses_only_where_they_are_proved() {
    let point = hypersolve::AlgebraicRootRepresentation::from_exact_value(&fraction(1, 2)).unwrap();
    let field = support::decided(RecursiveQuadraticField::base(
        vec![point, sqrt_two_root(), cube_root_two()],
        constant_tensor(3, real(1)),
        constant_tensor(3, real(1)),
    ))
    .expect("matching ranks");
    let base = base_arc(&field);
    assert_eq!(base.source_real_witnesses().len(), 3);
    assert_real_eq(
        base.source_real_witnesses()[0]
            .as_ref()
            .expect("point witness"),
        &fraction(1, 2),
    );
    // The quadratic source has a proved compact witness; the cubic does not.
    assert_real_eq(
        base.source_real_witnesses()[1]
            .as_ref()
            .expect("quadratic witness"),
        &root_of(2),
    );
    assert!(base.source_real_witnesses()[2].is_none());
}

/// Warming a cubic bracket must not affect a replacement axis, even
/// with the same symbol. A clone shares progress only for its own base.
#[test]
fn rebuilt_base_keeps_disjoint_cubic_brackets_separate() {
    let first = cube_root_two();
    let second = selected_root(
        vec![real(-9), real(0), real(0), real(1)],
        real(2),
        real(3),
        2,
    )
    .unwrap();
    let one = constant_tensor(1, real(1));
    let original = support::decided(RecursiveQuadraticField::base(
        vec![first.clone()],
        one.clone(),
        one,
    ))
    .unwrap();
    let base = base_arc(&original);
    let warm = base.source_box(8).unwrap();
    assert_real_lt(&warm[0].interval.upper, &second.interval.lower);
    assert_eq!(base.sources(), std::slice::from_ref(&first));

    let rebuilt = support::decided(RecursiveQuadraticField::base(
        vec![second.clone()],
        base.first_speed_squared().clone(),
        base.second_speed_squared().clone(),
    ))
    .unwrap();
    let replacement = base_arc(&rebuilt);
    assert_eq!(replacement.sources(), std::slice::from_ref(&second));
    assert_eq!(replacement.source_box(0).unwrap(), [second]);
    let refined = replacement.source_box(8).unwrap();
    assert_real_lt(&real(2), &refined[0].interval.lower);
    assert_real_lt(&refined[0].interval.upper, &real(3));
    assert_eq!(base_arc(&original.clone()).source_box(0).unwrap(), warm);
}

/// A shared witness for the stored constant one must agree with direct
/// reconstruction, even after a caller edits its own scalar copy.
#[test]
fn scalar_witness_on_a_clone_cannot_reverse_the_stored_sign() {
    let field = quadratic_base(2, 3);
    let value = field.constant(real(1)).unwrap();
    let alias = value.clone();
    assert!(alias.shares_storage(&value));
    assert!(alias.extension_coefficients().is_none());
    assert!(alias.cached_real_witness().is_none());
    assert!(value.is_coefficientwise_stored_one());
    assert_real_eq(
        &alias.exact_real_value_with_retained_witnesses().unwrap(),
        &real(1),
    );
    let witness: &Real = alias.cached_real_witness().unwrap();
    let opposite = -witness.clone();
    assert_real_eq(&opposite, &real(-1));
    assert_real_eq(value.cached_real_witness().unwrap(), &real(1));
    assert_real_eq(&value.compute_exact_real_witness().unwrap(), &real(1));
    assert_eq!(
        value.exact_real_witness_sign_through(-128),
        Classification::Decided(Some(RealSign::Positive))
    );
    let independent = field.constant(real(1)).unwrap();
    assert!(!value.shares_storage(&independent));
    assert!(independent.cached_real_witness().is_none());
}

/// Clones share the owner used for field arithmetic. Separately built bases can agree on sources and speeds.
#[test]
fn same_field_is_identity_not_structure() {
    let first = quadratic_base(2, 3);
    let second = quadratic_base(2, 3);
    assert!(first.same_field(&first.clone()));
    assert!(!first.same_field(&second));
    assert!(recursive_quadratic_bases_equivalent(
        &base_arc(&first),
        &base_arc(&second)
    ));
    assert!(!recursive_quadratic_bases_equivalent(
        &base_arc(&first),
        &base_arc(&quadratic_base(2, 5))
    ));
    assert!(!recursive_quadratic_bases_equivalent(
        &base_arc(&first),
        &base_arc(&quadratic_base(5, 3))
    ));

    let tower = Tower::over(first.clone());
    let other = Tower::over(first.clone());
    assert!(tower.first.same_field(&tower.first.clone()));
    assert!(!tower.first.same_field(&other.first));
    assert!(!tower.first.same_field(&first));
    assert!(!first.same_field(&tower.first));
}

/// Only a radicand owned by the immediate parent can define a new level.
#[test]
fn extension_requires_a_radicand_from_the_parent_field() {
    let base = quadratic_base(2, 3);
    let foreign = quadratic_base(2, 3);
    assert_eq!(
        base.extension(int_value(&foreign, [1, 1, 0, 0]))
            .unwrap_err(),
        UncertaintyReason::Unsupported
    );
    let tower = Tower::over(base.clone());
    // A base radicand does not belong to the extension itself.
    assert_eq!(
        tower
            .first
            .extension(int_value(&base, [2, 0, 0, 0]))
            .unwrap_err(),
        UncertaintyReason::Unsupported
    );
}

/// Check the empty base path and both generator handles in order in a depth-two tower.
#[test]
fn extension_path_lists_generators_from_the_base_outward() {
    let tower = Tower::new();
    let base = tower.second.retained_base();
    let path = tower.second.extension_path().unwrap();
    assert!(Arc::ptr_eq(base, &base_arc(&tower.base)));
    assert_eq!(path.len(), 2);
    assert!(Arc::ptr_eq(&path[0], &extension_arc(&tower.first)));
    assert!(Arc::ptr_eq(&path[1], &extension_arc(&tower.second)));
    assert!(tower.base.extension_path().unwrap().is_empty());
}

/// Square each positive generator against its retained parent radicand and check the fourth power against 1+√2.
#[test]
fn tower_generators_square_to_their_radicands() {
    let tower = Tower::new();
    let first = generator(&tower.first);
    let second = generator(&tower.second);
    assert_value(&first, &Tower::first_closed_form());
    assert_value(&second, &Tower::second_closed_form());

    let radicand = tower
        .first
        .lift(&int_value(&tower.base, [1, 1, 0, 0]))
        .expect("base values lift");
    let square = first.square().expect("square");
    assert!(
        square
            .subtract(&radicand)
            .expect("same field")
            .is_structurally_zero()
    );
    assert_value(&square, &(real(1) + root_of(2)));

    let second_square = second.square().expect("square");
    let lifted_first = tower.second.lift(&first).expect("lift");
    assert!(
        second_square
            .subtract(&lifted_first)
            .expect("same field")
            .is_structurally_zero()
    );
    // g2^4 = 1 + sqrt2.
    let fourth = second_square.square().expect("square");
    assert_value(&fourth, &(real(1) + root_of(2)));
}

/// Check rational constants at each level, same-field sharing and successful lifting only along an ancestor path.
#[test]
fn constants_and_lifts_preserve_exact_values() {
    let tower = Tower::new();
    for field in [&tower.base, &tower.first, &tower.second] {
        let zero = field.constant(Real::zero()).expect("zero");
        assert!(zero.is_coefficientwise_stored_zero());
        assert!(zero.is_structurally_zero());
        assert_value(&zero, &Real::zero());
        let one = field.constant(Real::one()).expect("one");
        assert!(one.is_coefficientwise_stored_one());
        assert!(!one.is_coefficientwise_stored_zero());
        let value = field.constant(fraction(-7, 3)).expect("constant");
        assert_value(&value, &fraction(-7, 3));
        assert!(!value.is_coefficientwise_stored_one());
        assert!(!value.is_structurally_zero());
    }

    let base_value = int_value(&tower.base, [1, -2, 3, 1]);
    let expected = base_closed_form(2, 3, [1, -2, 3, 1]);
    let lifted = tower
        .second
        .lift(&base_value)
        .expect("lift through the tower");
    assert!(lifted.field().same_field(&tower.second));
    assert_value(&lifted, &expected);
    // Lifting into the same field is the identity.
    assert!(
        tower
            .base
            .lift(&base_value)
            .expect("same field")
            .shares_storage(&base_value)
    );
    // A base field cannot receive a value of its own extension or of a
    // foreign base.
    assert!(
        tower.base.lift(&generator(&tower.first)).is_err_and(
            |reason| reason == hypersolve::classification::UncertaintyReason::Unsupported
        )
    );
    assert!(
        quadratic_base(2, 3)
            .lift(&int_value(&tower.base, [1, 0, 0, 0]))
            .is_err_and(
                |reason| reason == hypersolve::classification::UncertaintyReason::Unsupported
            )
    );
    assert!(
        tower
            .first
            .lift(&generator(&Tower::new().first))
            .is_err_and(
                |reason| reason == hypersolve::classification::UncertaintyReason::Unsupported
            )
    );
}

/// A cloned coefficient is still an unknown, a structural zero or a
/// nonzero according to its own evidence. Only a stored rational zero
/// satisfies the cheap coefficient test.
#[test]
fn shared_coefficients_preserve_distinct_zero_proofs() {
    let tower = Tower::new();
    for (scalar, stored, structural) in [
        (Real::zero(), true, true),
        (denested_zero(), false, true),
        (undecidable_zero(), false, false),
        (Real::one(), false, false),
    ] {
        let coefficient = tower.base.constant(scalar).unwrap();
        let shared = tower
            .first
            .element(coefficient.clone(), coefficient)
            .unwrap();
        assert_eq!(shared.is_coefficientwise_stored_zero(), stored);
        assert_eq!(shared.is_structurally_zero(), structural);
        assert!(!shared.is_coefficientwise_stored_one());
        assert_eq!(shared.is_coefficientwise_stored_zero(), stored);
    }
    let zero = tower.base.constant(Real::zero()).unwrap();
    let one = tower.base.constant(Real::one()).unwrap();
    for (retained, radical, unit) in [(one.clone(), zero.clone(), true), (zero, one, false)] {
        let value = tower.first.element(retained, radical).unwrap();
        assert!(!value.is_coefficientwise_stored_zero());
        assert!(!value.is_structurally_zero());
        assert_eq!(value.is_coefficientwise_stored_one(), unit);
    }
}

/// Constant zero shares its two coefficients at every level. One
/// structural query needs exactly the four base scalar checks. Two
/// independently constructed siblings still need both proofs.
#[cfg(feature = "dispatch-trace")]
#[test]
fn shared_zero_visits_each_sibling_pair_once() {
    use hyperreal::dispatch_trace;
    let check = |zero: &RecursiveQuadraticValue, count| {
        for policy in [TestContext::strict(), TestContext::approximate()] {
            dispatch_trace::reset();
            dispatch_trace::with_recording(|| {
                assert!(zero.is_coefficientwise_stored_zero());
                assert_sign(zero.sign(&policy), RealSign::Zero);
                assert!(zero.is_structurally_zero());
            });
            let trace = dispatch_trace::take_trace();
            assert_eq!(trace.path_count("real", "zero_status", "zero-scale"), count);
            assert_eq!(policy.approximations(), 0);
        }
    };
    let mut field = quadratic_base(2, 3);
    for prime in [
        5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41, 43, 47, 53, 59, 61, 67, 71, 73, 79, 83, 89,
    ] {
        let parent = field;
        field = parent
            .extension(parent.constant(real(prime)).unwrap())
            .unwrap();
        let shared = field.constant(Real::zero()).unwrap();
        let (a, b) = shared.extension_coefficients().unwrap();
        assert!(a.shares_storage(b));
        check(&shared, 4);
        let separate = parent.constant(Real::zero()).unwrap();
        assert!(!a.shares_storage(&separate));
        check(&field.element(a.clone(), separate).unwrap(), 8);
    }
}

/// Form 3+√3√(1+√2) and reject either coefficient when its owner differs from the immediate parent.
#[test]
fn element_requires_an_extension_and_parent_coefficients() {
    let tower = Tower::new();
    let one = tower.base.constant(Real::one()).expect("one");
    assert_eq!(
        tower.base.element(one.clone(), one.clone()).unwrap_err(),
        UncertaintyReason::Unsupported
    );
    let value = tower
        .first
        .element(
            int_value(&tower.base, [3, 0, 0, 0]),
            int_value(&tower.base, [0, 0, 1, 0]),
        )
        .expect("parent coefficients");
    // 3 + sqrt3 * sqrt(1 + sqrt2).
    assert_value(&value, &(real(3) + root_of(3) * Tower::first_closed_form()));
    let foreign = quadratic_base(2, 3).constant(Real::one()).expect("one");
    assert_eq!(
        tower
            .first
            .element(foreign.clone(), one.clone())
            .unwrap_err(),
        UncertaintyReason::Unsupported
    );
    assert_eq!(
        tower.first.element(one, foreign.clone()).unwrap_err(),
        UncertaintyReason::Unsupported
    );
    assert_eq!(
        RecursiveQuadraticValue::from_extension(
            extension_arc(&tower.first),
            foreign.clone(),
            foreign
        )
        .unwrap_err(),
        UncertaintyReason::Unsupported
    );
}

/// Exercise all four coefficient ranks and reduce the square of the selected √2 coordinate to two.
#[test]
fn from_base_rejects_rank_mismatches_and_reduces_at_the_tuple() {
    let field = support::decided(RecursiveQuadraticField::base(
        vec![sqrt_two_root()],
        constant_tensor(1, real(1)),
        constant_tensor(1, real(1)),
    ))
    .expect("rank one");
    let base = base_arc(&field);
    let rank_zero = constant_tensor(0, real(1));
    let rank_one = constant_tensor(1, real(1));
    for index in 0..4 {
        let mut parts = [
            rank_one.clone(),
            rank_one.clone(),
            rank_one.clone(),
            rank_one.clone(),
        ];
        parts[index] = rank_zero.clone();
        let [rational, first, second, product] = parts;
        assert_eq!(
            RecursiveQuadraticValue::from_base(
                base.clone(),
                TwoSquareRootExpression {
                    rational,
                    first,
                    second,
                    product,
                },
            )
            .unwrap_err(),
            UncertaintyReason::Unsupported
        );
    }
    // x^2 at the selected root x = sqrt2 reduces to the exact constant 2.
    let square = axis_value(
        &field,
        &[real(0), real(0), real(1)],
        &[real(0)],
        &[real(0)],
        &[real(0)],
    )
    .expect("value");
    assert_value(&square, &real(2));
    let difference = square
        .subtract(&field.constant(real(2)).expect("constant"))
        .expect("same field");
    assert!(difference.is_structurally_zero());
}

/// Compare base ring arithmetic with products of scalar radicals and require a structural zero for the additive round trip.
#[test]
fn base_arithmetic_matches_exact_closed_forms() {
    let field = quadratic_base(2, 3);
    let cases = [[1, 2, -1, 3], [0, 1, 1, 0], [-4, 0, 2, -1], [5, -3, 0, 2]];
    for left in cases {
        for right in cases {
            let a = int_value(&field, left);
            let b = int_value(&field, right);
            let expected_a = base_closed_form(2, 3, left);
            let expected_b = base_closed_form(2, 3, right);
            assert_value(&a.add(&b).expect("sum"), &(&expected_a + &expected_b));
            assert_value(
                &a.subtract(&b).expect("difference"),
                &(&expected_a - &expected_b),
            );
            assert_value(
                &a.multiply(&b).expect("product"),
                &(&expected_a * &expected_b),
            );
            // (a + b) - b == a, with an exact structural zero residual.
            let round_trip = a.add(&b).unwrap().subtract(&b).unwrap();
            assert!(round_trip.subtract(&a).unwrap().is_structurally_zero());
        }
        let a = int_value(&field, left);
        let expected = base_closed_form(2, 3, left);
        assert_value(&a.square().expect("square"), &(&expected * &expected));
        assert_value(
            &a.scale(&fraction(-3, 2)).expect("scale"),
            &(&expected * fraction(-3, 2)),
        );
    }
}

/// Exercise zero and one shortcuts in both operand orders, including owner checks on unrelated fields.
#[test]
fn arithmetic_shortcuts_preserve_identity_and_reject_foreign_operands() {
    let field = quadratic_base(2, 3);
    let value = int_value(&field, [1, 2, 0, -1]);
    let zero = field.constant(Real::zero()).unwrap();
    let one = field.constant(Real::one()).unwrap();
    assert!(zero.add(&value).unwrap().shares_storage(&value));
    assert!(value.add(&zero).unwrap().shares_storage(&value));
    assert!(value.subtract(&zero).unwrap().shares_storage(&value));
    assert!(value.multiply(&one).unwrap().shares_storage(&value));
    assert!(one.multiply(&value).unwrap().shares_storage(&value));
    assert!(
        value
            .multiply(&zero)
            .unwrap()
            .is_coefficientwise_stored_zero()
    );
    assert!(
        zero.multiply(&value)
            .unwrap()
            .is_coefficientwise_stored_zero()
    );
    assert!(value.scale(&Real::one()).unwrap().shares_storage(&value));
    assert!(
        value
            .scale(&Real::zero())
            .unwrap()
            .is_coefficientwise_stored_zero()
    );
    assert!(zero.square().unwrap().is_coefficientwise_stored_zero());
    assert!(one.square().unwrap().is_coefficientwise_stored_one());
    // Multiplying a value by itself is its square.
    let expected = base_closed_form(2, 3, [1, 2, 0, -1]);
    assert_value(&value.multiply(&value).unwrap(), &(&expected * &expected));

    let foreign = int_value(&quadratic_base(2, 3), [1, 0, 0, 0]);
    assert!(
        value.add(&foreign).is_err_and(
            |reason| reason == hypersolve::classification::UncertaintyReason::Unsupported
        )
    );
    assert!(
        value.subtract(&foreign).is_err_and(
            |reason| reason == hypersolve::classification::UncertaintyReason::Unsupported
        )
    );
    assert!(
        value.multiply(&foreign).is_err_and(
            |reason| reason == hypersolve::classification::UncertaintyReason::Unsupported
        )
    );
    assert!(
        value.extension_cross_term(&value).is_err_and(
            |reason| reason == hypersolve::classification::UncertaintyReason::Unsupported
        )
    );
    let tower = Tower::over(field.clone());
    let lifted = tower.first.lift(&value).unwrap();
    assert!(
        lifted.add(&value).is_err_and(
            |reason| reason == hypersolve::classification::UncertaintyReason::Unsupported
        )
    );
    assert!(
        lifted.multiply(&value).is_err_and(
            |reason| reason == hypersolve::classification::UncertaintyReason::Unsupported
        )
    );
}

/// Check nested products, the coefficient of the first extension generator and a difference of squares at depth two.
#[test]
fn extension_arithmetic_matches_nested_radical_closed_forms() {
    let tower = Tower::new();
    let g1 = Tower::first_closed_form();
    let g2 = Tower::second_closed_form();
    // a = 1 + sqrt3 * g1, b = sqrt2 - g1.
    let a = tower
        .first
        .element(
            int_value(&tower.base, [1, 0, 0, 0]),
            int_value(&tower.base, [0, 0, 1, 0]),
        )
        .unwrap();
    let b = tower
        .first
        .element(
            int_value(&tower.base, [0, 1, 0, 0]),
            int_value(&tower.base, [-1, 0, 0, 0]),
        )
        .unwrap();
    let expected_a = real(1) + root_of(3) * &g1;
    let expected_b = root_of(2) - &g1;
    assert_value(&a.add(&b).unwrap(), &(&expected_a + &expected_b));
    assert_value(&a.subtract(&b).unwrap(), &(&expected_a - &expected_b));
    assert_value(&a.multiply(&b).unwrap(), &(&expected_a * &expected_b));
    assert_value(&a.square().unwrap(), &(&expected_a * &expected_a));
    assert_value(&a.scale(&real(-2)).unwrap(), &(&expected_a * real(-2)));
    // The cross term of (r1 + s1 g)(r2 + s2 g) is r1 s2 + s1 r2.
    let cross = a.extension_cross_term(&b).unwrap();
    assert_value(&cross, &(real(-1) + root_of(3) * root_of(2)));
    assert!(
        a.extension_cross_term(&generator(&Tower::new().first))
            .is_err_and(
                |reason| reason == hypersolve::classification::UncertaintyReason::Unsupported
            )
    );

    // Depth-two arithmetic: (g2 + 1)(g2 - 1) = g2^2 - 1 = g1 - 1.
    let second = generator(&tower.second);
    let one = tower.second.constant(Real::one()).unwrap();
    let product = second
        .add(&one)
        .unwrap()
        .multiply(&second.subtract(&one).unwrap())
        .unwrap();
    assert_value(&product, &(&g2 * &g2 - real(1)));
    assert_value(&product, &(&g1 - real(1)));
}

/// Compare stored terms, witnesses for dependent speed roots, and both coordinates of extension values.
#[test]
fn stored_equivalence_is_an_exact_certificate() {
    let field = quadratic_base(2, 3);
    let value = int_value(&field, [1, 2, 3, 4]);
    assert!(value.is_stored_equivalent_to(&value.clone()));
    assert!(value.is_stored_equivalent_to(&int_value(&field, [1, 2, 3, 4])));
    // Construct the same coefficient by exact division.
    let quotient = base_value(
        &field,
        [(real(2) / real(2)).unwrap(), real(2), real(3), real(4)],
    );
    assert!(value.is_stored_equivalent_to(&quotient));
    assert!(!value.is_stored_equivalent_to(&int_value(&field, [1, 2, 3, 5])));
    // Values of different fields with different values are not equivalent.
    assert!(!value.is_stored_equivalent_to(&int_value(&quadratic_base(2, 3), [1, 2, 3, 5])));

    // Speeds 2 and 8 give two stored forms of 2*sqrt2 = sqrt8; the exact
    // witnesses identify them even though their coefficients differ.
    let dependent = quadratic_base(2, 8);
    let first = int_value(&dependent, [0, 2, 0, 0]);
    let second = int_value(&dependent, [0, 0, 1, 0]);
    assert!(first.is_stored_equivalent_to(&second));
    assert!(!first.is_stored_equivalent_to(&int_value(&dependent, [0, 0, 2, 0])));

    let tower = Tower::over(field.clone());
    let a = tower.first.element(value.clone(), value.clone()).unwrap();
    let b = tower
        .first
        .element(int_value(&field, [1, 2, 3, 4]), quotient.clone())
        .unwrap();
    assert!(a.is_stored_equivalent_to(&b));
    assert!(!a.is_stored_equivalent_to(&tower.first.lift(&value).unwrap()));
    assert!(!a.is_stored_equivalent_to(&value));
    assert!(!value.is_stored_equivalent_to(&a));
}

/// Use a common cubic coordinate to distinguish unequal radical expressions without scalar witnesses.
#[test]
fn stored_equivalence_never_identifies_different_unwitnessed_values() {
    let field = support::decided(RecursiveQuadraticField::base(
        vec![cube_root_two()],
        constant_tensor(1, real(2)),
        constant_tensor(1, real(8)),
    ))
    .unwrap();
    // c + 2*sqrt2 and c + sqrt8 are equal; c + 3*sqrt2 is not. The cube
    // root has no compact witness, so only a positive certificate counts.
    let first = axis_value(
        &field,
        &[real(0), real(1)],
        &[real(2)],
        &[real(0)],
        &[real(0)],
    )
    .unwrap();
    let second = axis_value(
        &field,
        &[real(0), real(1)],
        &[real(0)],
        &[real(1)],
        &[real(0)],
    )
    .unwrap();
    let different = axis_value(
        &field,
        &[real(0), real(1)],
        &[real(3)],
        &[real(0)],
        &[real(0)],
    )
    .unwrap();
    assert!(first.exact_real_value_with_retained_witnesses().is_none());
    assert!(!first.is_stored_equivalent_to(&different));
    assert!(!second.is_stored_equivalent_to(&different));
    assert!(first.is_stored_equivalent_to(&first.clone()));
}

/// Observe the witness cache before direct computation and after retained replay of the same generator.
#[test]
fn exact_witnesses_follow_the_tower_and_cache() {
    let tower = Tower::new();
    let value = tower
        .second
        .element(
            tower.first.constant(real(2)).unwrap(),
            tower.first.constant(Real::zero()).unwrap(),
        )
        .unwrap();
    // A zero radical part reuses the retained witness directly.
    assert_value(&value, &real(2));
    assert!(value.cached_real_witness().is_some());
    let fresh = generator(&tower.second);
    assert!(fresh.cached_real_witness().is_none());
    let computed = fresh.compute_exact_real_witness().unwrap();
    assert_real_eq(&computed, &Tower::second_closed_form());
    // compute does not populate the cache; the retained accessor does.
    assert!(fresh.cached_real_witness().is_none());
    assert_value(&fresh, &Tower::second_closed_form());
    assert!(fresh.cached_real_witness().is_some());
    assert_value(&fresh, &Tower::second_closed_form());
}

/// Require a real witness only for source axes and square roots with nonzero coefficients.
#[test]
fn exact_witnesses_decline_for_negative_radicands_and_unwitnessed_axes() {
    let base = quadratic_base(2, 3);
    // The extension constructor does not certify positivity; the witness
    // evaluator must then refuse the imaginary square root.
    let imaginary = base.extension(int_value(&base, [-1, 0, 0, 0])).unwrap();
    let root = generator(&imaginary);
    assert!(root.exact_real_value_with_retained_witnesses().is_none());
    // A value whose radical part vanishes still has a real witness.
    let rational = imaginary.constant(real(5)).unwrap();
    assert_value(&rational, &real(5));

    let cubic = support::decided(RecursiveQuadraticField::base(
        vec![cube_root_two()],
        constant_tensor(1, real(1)),
        constant_tensor(1, real(1)),
    ))
    .unwrap();
    let axis = decided(cubic.retained_root_value(&cube_root_two())).unwrap();
    assert!(axis.exact_real_value_with_retained_witnesses().is_none());
    // Constants need no source witness.
    assert_value(&cubic.constant(real(3)).unwrap(), &real(3));

    // A negative base speed has no positive real root.
    let negative = quadratic_base(-2, 3);
    assert!(
        int_value(&negative, [0, 1, 0, 0])
            .exact_real_value_with_retained_witnesses()
            .is_none()
    );
    // A zero coefficient for that root never evaluates it.
    assert_value(&int_value(&negative, [1, 0, 1, 0]), &(real(1) + root_of(3)));
}

/// Import the selected quadratic and cubic axes, replay their equations and decline an absent cubic axis.
#[test]
fn retained_root_value_imports_only_existing_axes() {
    let field = support::decided(RecursiveQuadraticField::base(
        vec![sqrt_two_root(), cube_root_two()],
        constant_tensor(2, real(1)),
        constant_tensor(2, real(1)),
    ))
    .unwrap();
    let tower = field.extension(field.constant(real(3)).unwrap()).unwrap();
    let sqrt_two = decided(tower.retained_root_value(&sqrt_two_root())).unwrap();
    assert!(sqrt_two.field().same_field(&tower));
    assert_value(&sqrt_two, &root_of(2));
    // x^2 - 2 vanishes at the imported root.
    let residual = sqrt_two
        .square()
        .unwrap()
        .subtract(&tower.constant(real(2)).unwrap())
        .unwrap();
    assert!(residual.is_structurally_zero());
    let cube = decided(field.retained_root_value(&cube_root_two())).unwrap();
    let cubed = cube.square().unwrap().multiply(&cube).unwrap();
    assert!(
        cubed
            .subtract(&field.constant(real(2)).unwrap())
            .unwrap()
            .is_structurally_zero()
    );
    // A source that is not an axis of the field is not imported.
    assert!(decided(tower.retained_root_value(&cube_root_three())).is_none());
}

/// Recover previously adjoined positive generators through the tower and decline unmatched radicands.
#[test]
fn retained_positive_square_root_recovers_authored_generators_only() {
    let tower = Tower::new();
    let radicand = int_value(&tower.base, [1, 1, 0, 0]);
    let root = decided(tower.second.retained_positive_square_root(&radicand)).unwrap();
    assert!(root.field().same_field(&tower.second));
    assert_value(&root, &Tower::first_closed_form());
    // The square of the second generator is the first generator.
    let first = generator(&tower.first);
    let root = decided(tower.second.retained_positive_square_root(&first)).unwrap();
    assert_value(&root, &Tower::second_closed_form());
    // A radicand without an authored generator, or from a foreign field.
    assert!(
        decided(
            tower
                .second
                .retained_positive_square_root(&int_value(&tower.base, [5, 0, 0, 0]))
        )
        .is_none()
    );
    assert!(
        decided(
            tower
                .first
                .retained_positive_square_root(&int_value(&quadratic_base(2, 3), [1, 1, 0, 0]))
        )
        .is_none()
    );
    assert!(decided(tower.base.retained_positive_square_root(&radicand)).is_none());
}

/// Transport two generators to an equivalent base, check their correspondence and compare a mixed value there.
#[test]
fn rebasing_replays_every_generator_over_an_equivalent_base() {
    let tower = Tower::new();
    let target = quadratic_base(2, 3);
    let (rebased, embeddings) = tower
        .second
        .rebased_to_equivalent_base(base_arc(&target))
        .unwrap();
    assert_eq!(embeddings.len(), 2);
    assert!(Arc::ptr_eq(&base_arc(&rebased), &base_arc(&target)));
    assert!(Arc::ptr_eq(
        embeddings[0].source(),
        &extension_arc(&tower.first)
    ));
    assert!(Arc::ptr_eq(
        embeddings[1].source(),
        &extension_arc(&tower.second)
    ));
    assert!(Arc::ptr_eq(
        embeddings[1].target(),
        &extension_arc(&rebased)
    ));

    let value = tower
        .second
        .element(
            generator(&tower.first).scale(&real(3)).unwrap(),
            tower
                .first
                .lift(&int_value(&tower.base, [0, 1, 0, 0]))
                .unwrap(),
        )
        .unwrap();
    let expected = real(3) * Tower::first_closed_form() + root_of(2) * Tower::second_closed_form();
    assert_value(&value, &expected);
    let moved = value
        .rebased_to_equivalent_base(base_arc(&target), &embeddings)
        .unwrap();
    assert!(moved.field().same_field(&rebased));
    assert_value(&moved, &expected);

    // Inequivalent bases refuse to rebase.
    let other = quadratic_base(2, 5);
    assert!(
        tower
            .second
            .rebased_to_equivalent_base(base_arc(&other))
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
    assert!(
        int_value(&tower.base, [1, 0, 0, 0])
            .rebased_to_equivalent_base(base_arc(&other), &[])
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
    // An extension value without its generator correspondence is refused.
    assert!(
        value
            .rebased_to_equivalent_base(base_arc(&target), &[])
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
}

/// Embed a prefix into an independently built deeper tower and decline mismatched depth, radicands and base speeds.
#[test]
fn embeddings_into_an_existing_equivalent_tower_require_equal_radicands() {
    let tower = Tower::new();
    let replay = Tower::over(quadratic_base(2, 3));
    let (base, embeddings) = tower
        .first
        .extension_embeddings_to_equivalent_tower(&replay.second)
        .unwrap();
    assert!(Arc::ptr_eq(&base, &base_arc(&replay.base)));
    assert_eq!(embeddings.len(), 1);
    assert!(Arc::ptr_eq(
        embeddings[0].target(),
        &extension_arc(&replay.first)
    ));
    // The rebased generator names the target's authored root and lifts
    // through the deeper target tower.
    let rebased = generator(&tower.first)
        .rebased_to_equivalent_base(base, &embeddings)
        .unwrap();
    assert!(rebased.field().same_field(&replay.first));
    let lifted = replay.second.lift(&rebased).unwrap();
    assert_value(&lifted, &Tower::first_closed_form());
    assert!(
        lifted
            .subtract(&replay.second.lift(&generator(&replay.first)).unwrap())
            .unwrap()
            .is_structurally_zero()
    );

    // A deeper source than target cannot embed.
    assert!(
        tower
            .second
            .extension_embeddings_to_equivalent_tower(&replay.first)
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
    // A different radicand names a different generator.
    let other_base = quadratic_base(2, 3);
    let different = other_base
        .extension(int_value(&other_base, [2, 1, 0, 0]))
        .unwrap();
    assert!(
        tower
            .first
            .extension_embeddings_to_equivalent_tower(&different)
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
    // An inequivalent base cannot host the tower.
    let inequivalent = Tower::over(quadratic_base(3, 2));
    assert!(
        tower
            .first
            .extension_embeddings_to_equivalent_tower(&inequivalent.first)
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
}

/// Refuse a foreign base value or extension generator when the required correspondence is absent.
#[test]
fn embed_value_declines_values_without_a_correspondence() {
    let tower = Tower::new();
    let foreign = quadratic_base(2, 3);
    assert!(
        tower
            .first
            .embed_value(&int_value(&foreign, [1, 0, 0, 0]), &[])
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
    let other = Tower::new();
    assert!(
        tower
            .first
            .embed_value(&generator(&other.first), &[])
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
}

/// Check the shared-base precondition for joining separately allocated towers.
#[test]
fn joins_of_foreign_bases_are_decided_absent() {
    let policy = TestContext::strict();
    let first = Tower::new();
    let second = Tower::new();
    let joined = first.first.joined_with(&second.first, &policy).unwrap();
    assert!(matches!(joined, Classification::Decided(None)));
}

/// Check both orders of joining an ancestor and descendant and consume the returned generator maps.
#[test]
fn joins_with_shared_prefixes_reuse_or_replay_generators() {
    let policy = TestContext::strict();
    let tower = Tower::new();
    let Classification::Decided(Some((joined, embeddings))) =
        tower.second.joined_with(&tower.first, &policy).unwrap()
    else {
        panic!("a shared prefix joins");
    };
    assert!(joined.same_field(&tower.second));
    assert!(embeddings.is_empty());
    // Joining from the ancestor replays the descendant's generators into a
    // transient tower; it does not adopt the other tower by identity.
    let Classification::Decided(Some((joined, embeddings))) =
        tower.base.joined_with(&tower.second, &policy).unwrap()
    else {
        panic!("a descendant joins");
    };
    assert_eq!(joined.extension_depth(), 2);
    assert_eq!(embeddings.len(), 2);
    let image = joined
        .embed_value(&generator(&tower.second), &embeddings)
        .unwrap();
    assert_value(&image, &Tower::second_closed_form());
    let first_image = joined
        .embed_value(&generator(&tower.first), &embeddings)
        .unwrap();
    assert!(first_image.field().same_field(&joined));
    assert_value(&first_image, &Tower::first_closed_form());
}

/// Use one positive generator for separately constructed extensions with the same radicand.
#[test]
fn joins_identify_separately_authored_equal_generators() {
    let policy = TestContext::strict();
    let base = quadratic_base(2, 3);
    let first = base.extension(int_value(&base, [1, 1, 0, 0])).unwrap();
    let second = base.extension(int_value(&base, [1, 1, 0, 0])).unwrap();
    let Classification::Decided(Some((joined, embeddings))) =
        first.joined_with(&second, &policy).unwrap()
    else {
        panic!("equal radicands join");
    };
    // The second generator is the same positive root; nothing is adjoined.
    assert!(joined.same_field(&first));
    assert_eq!(embeddings.len(), 1);
    let image = joined
        .embed_value(&generator(&second), &embeddings)
        .unwrap();
    let difference = image.subtract(&generator(&first)).unwrap();
    assert!(difference.is_structurally_zero());
}

/// Retain both different positive roots in a depth-two join and multiply their images there.
#[test]
fn joins_adjoin_independent_generators_and_keep_both_roots() {
    let policy = TestContext::strict();
    let base = quadratic_base(2, 3);
    let first = base.extension(int_value(&base, [1, 1, 0, 0])).unwrap();
    let second = base.extension(int_value(&base, [2, 0, 1, 0])).unwrap();
    let Classification::Decided(Some((joined, embeddings))) =
        first.joined_with(&second, &policy).unwrap()
    else {
        panic!("independent radicands join");
    };
    assert_eq!(joined.extension_depth(), 2);
    assert_eq!(embeddings.len(), 1);
    let first_root = joined.lift(&generator(&first)).unwrap();
    let second_root = joined
        .embed_value(&generator(&second), &embeddings)
        .unwrap();
    assert_value(&first_root, &Tower::first_closed_form());
    let expected_second = sqrt(real(2) + root_of(3));
    assert_value(&second_root, &expected_second);
    // Both generators square to their own radicands in the joined field.
    let radicand = joined.lift(&int_value(&base, [2, 0, 1, 0])).unwrap();
    assert!(
        second_root
            .square()
            .unwrap()
            .subtract(&radicand)
            .unwrap()
            .is_structurally_zero()
    );
    let product = first_root.multiply(&second_root).unwrap();
    assert_value(&product, &(Tower::first_closed_form() * expected_second));
}

/// Reuse an extension after proving c+2√2 and c+√8 equal over an unwitnessed cubic source.
#[test]
fn joins_prove_equal_generators_whose_stored_radicands_differ() {
    let policy = TestContext::strict();
    let field = support::decided(RecursiveQuadraticField::base(
        vec![cube_root_two()],
        constant_tensor(1, real(2)),
        constant_tensor(1, real(8)),
    ))
    .unwrap();
    // c + 2*sqrt2 == c + sqrt8 with c = 2^(1/3): only an exact sign proof,
    // not stored coefficients, identifies these generators.
    let first_radicand = axis_value(
        &field,
        &[real(0), real(1)],
        &[real(2)],
        &[real(0)],
        &[real(0)],
    )
    .unwrap();
    let second_radicand = axis_value(
        &field,
        &[real(0), real(1)],
        &[real(0)],
        &[real(1)],
        &[real(0)],
    )
    .unwrap();
    let first = field.extension(first_radicand).unwrap();
    let second = field.extension(second_radicand).unwrap();
    let Classification::Decided(Some((joined, embeddings))) =
        first.joined_with(&second, &policy).unwrap()
    else {
        panic!("equal radicands join");
    };
    assert!(joined.same_field(&first));
    assert_eq!(embeddings.len(), 1);
    assert!(Arc::ptr_eq(embeddings[0].target(), &extension_arc(&first)));
}

/// Evaluate w²+2xw−3xy+y² in the tower and reject a degree below two or a foreign denominator coordinate.
#[test]
fn bivariate_homogeneous_evaluation_matches_the_closed_form() {
    let tower = Tower::new();
    // P(x, y) = 1 + 2x - 3xy + y^2, homogenized at degree 2:
    // w^2 + 2xw - 3xy + y^2.
    let polynomial = BivariatePolynomial::new(vec![
        vec![real(1), real(0), real(1)],
        vec![real(2), real(-3)],
    ]);
    let x = generator(&tower.first);
    let y = tower
        .first
        .lift(&int_value(&tower.base, [0, 1, 0, 0]))
        .unwrap();
    let w = tower.first.constant(real(2)).unwrap();
    let value = evaluate_bivariate_homogeneous_polynomial(&polynomial, &x, &y, &w, 2).unwrap();
    let gx = Tower::first_closed_form();
    let gy = root_of(2);
    let gw = real(2);
    let expected = &gw * &gw + real(2) * &gx * &gw - real(3) * &gx * &gy + &gy * &gy;
    assert_value(&value, &expected);
    // A homogenizing degree below the total degree is refused.
    assert!(
        evaluate_bivariate_homogeneous_polynomial(&polynomial, &x, &y, &w, 1).is_err_and(
            |reason| reason == hypersolve::classification::UncertaintyReason::Unsupported
        )
    );
    // Coordinates from different fields cannot compose.
    let foreign = Tower::new().first.constant(real(1)).unwrap();
    assert!(
        evaluate_bivariate_homogeneous_polynomial(&polynomial, &x, &y, &foreign, 2).is_err_and(
            |reason| reason == hypersolve::classification::UncertaintyReason::Unsupported
        )
    );
}

/// Recover a single positive multiplier and its square root, including a zero leading slot and mismatched controls.
#[test]
fn dense_exact_positive_scale_requires_a_positive_coefficientwise_multiple() {
    let reference = axis_tensor(&[real(1), real(2), real(3)]);
    let scaled = axis_tensor(&[real(4), real(8), real(12)]);
    assert_real_eq(
        &decided(dense_exact_positive_scale(&scaled, &reference)).unwrap(),
        &real(4),
    );
    assert_real_eq(
        &decided(dense_positive_square_root_scale(&scaled, &reference)).unwrap(),
        &real(2),
    );
    let negative = axis_tensor(&[real(-4), real(-8), real(-12)]);
    assert!(decided(dense_exact_positive_scale(&negative, &reference)).is_none());
    let skewed = axis_tensor(&[real(4), real(8), real(13)]);
    assert!(decided(dense_exact_positive_scale(&skewed, &reference)).is_none());
    let zero = DenseTensorPolynomial::zero(vec![3]).unwrap();
    assert!(decided(dense_exact_positive_scale(&scaled, &zero)).is_none());
    assert!(
        decided(dense_exact_positive_scale(
            &constant_tensor(0, real(4)),
            &reference
        ))
        .is_none()
    );
    // The pivot is the first nonzero reference coefficient.
    let shifted = axis_tensor(&[real(0), real(3)]);
    let shifted_scaled = axis_tensor(&[real(0), real(27)]);
    assert_real_eq(
        &decided(dense_positive_square_root_scale(&shifted_scaled, &shifted)).unwrap(),
        &real(3),
    );
}

/// Compare the two base generators against positive √5 and √7 and check rank on a rational import.
#[test]
fn base_generators_are_the_positive_speed_roots() {
    let field = quadratic_base(5, 7);
    let base = base_arc(&field);
    assert_value(
        &decided(recursive_quadratic_base_generator(&base, true)),
        &root_of(5),
    );
    assert_value(
        &decided(recursive_quadratic_base_generator(&base, false)),
        &root_of(7),
    );
    let rational = recursive_quadratic_rational_value(&base, constant_tensor(0, real(9))).unwrap();
    assert_value(&rational, &real(9));
    assert!(
        recursive_quadratic_rational_value(&base, constant_tensor(1, real(9)))
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
}

/// Map repeated quadratic and cubic selections to their first positions in the ordered union.
#[test]
fn source_union_deduplicates_equal_sources_in_order() {
    let sqrt_two = sqrt_two_root();
    let cube = cube_root_two();
    let (sources, first_axes, second_axes) = decided(recursive_quadratic_source_union(
        &[sqrt_two.clone(), cube.clone(), sqrt_two.clone()],
        &[cube_root_three(), cube.clone()],
    ));
    assert_eq!(sources.len(), 3);
    assert_eq!(first_axes, vec![0, 1, 0]);
    assert_eq!(second_axes, vec![2, 1]);
}

/// Recover a polynomial square root, convolve the even-valuation example and reject four incompatible inputs.
#[test]
fn polynomial_square_roots_are_exact_or_absent() {
    let policy = TestContext::strict();
    // (1 + 2t + 3t^2)^2 = 1 + 4t + 10t^2 + 12t^3 + 9t^4.
    let square = [1, 4, 10, 12, 9].map(real);
    let Classification::Decided(Some(root)) = polynomial_square_root(&square, &policy).unwrap()
    else {
        panic!("perfect square");
    };
    assert_eq!(root.len(), 3);
    for (actual, expected) in root.iter().zip([1, 2, 3]) {
        assert_real_eq(actual, &real(expected));
    }
    // (t * (2 + t))² = 4t² + 4t³ + t⁴, padded by one trailing zero.
    let shifted = [0, 0, 4, 4, 1, 0].map(real);
    let Classification::Decided(Some(root)) = polynomial_square_root(&shifted, &policy).unwrap()
    else {
        panic!("shifted perfect square");
    };
    let replay: Vec<Real> = (0..5)
        .map(|power| {
            let mut sum = Real::zero();
            for left in 0..=power {
                let right = power - left;
                if left < root.len() && right < root.len() {
                    sum += &root[left] * &root[right];
                }
            }
            sum
        })
        .collect();
    assert_eq!(root.len(), 3);
    for (actual, expected) in replay.iter().zip([0, 0, 4, 4, 1]) {
        assert_real_eq(actual, &real(expected));
    }
    // The zero polynomial has the zero root.
    let Classification::Decided(Some(root)) =
        polynomial_square_root(&[real(0), real(0)], &policy).unwrap()
    else {
        panic!("the zero polynomial is a square");
    };
    assert_eq!(root.len(), 1);
    assert_real_eq(&root[0], &Real::zero());
    // Odd valuation, odd degree, negative constant and non-square inputs.
    for coefficients in [
        vec![real(0), real(1), real(1)],
        vec![real(1), real(1)],
        vec![real(-1), real(0), real(1)],
        vec![real(1), real(0), real(1)],
    ] {
        assert_eq!(
            polynomial_square_root(&coefficients, &policy).unwrap(),
            Classification::Decided(None)
        );
    }
}

/// Compare ascending product, sum, difference and scaled coefficients in a quadratic extension.
#[test]
fn polynomial_projection_combination_and_products_are_exact() {
    let tower = Tower::new();
    let g = generator(&tower.first);
    let one = tower.first.constant(Real::one()).unwrap();
    // (1 + g t)(1 - g t) = 1 - g^2 t^2.
    let left = vec![one.clone(), g.clone()];
    let right = vec![one.clone(), g.scale(&real(-1)).unwrap()];
    let product = recursive_quadratic_polynomial_multiply(&left, &right).unwrap();
    assert_eq!(product.len(), 3);
    assert_value(&product[0], &real(1));
    assert!(product[1].is_structurally_zero());
    assert_value(&product[2], &(-(real(1) + root_of(2))));
    assert!(
        recursive_quadratic_polynomial_multiply(&[], &right).is_err_and(
            |reason| reason == hypersolve::classification::UncertaintyReason::Unsupported
        )
    );
    assert!(
        recursive_quadratic_polynomial_multiply(&left, &[]).is_err_and(
            |reason| reason == hypersolve::classification::UncertaintyReason::Unsupported
        )
    );

    let sum = recursive_quadratic_polynomial_combine(&left, &product, false).unwrap();
    assert_eq!(sum.len(), 3);
    assert_value(&sum[0], &real(2));
    assert_value(&sum[1], &Tower::first_closed_form());
    assert_value(&sum[2], &(-(real(1) + root_of(2))));
    let difference = recursive_quadratic_polynomial_combine(&product, &left, true).unwrap();
    assert_eq!(difference.len(), 3);
    assert_value(&difference[0], &real(0));
    assert_value(&difference[1], &(-Tower::first_closed_form()));
    assert_value(&difference[2], &(-(real(1) + root_of(2))));
    assert!(
        recursive_quadratic_polynomial_combine(&[], &[], false).is_err_and(
            |reason| reason == hypersolve::classification::UncertaintyReason::Unsupported
        )
    );

    let scaled = recursive_quadratic_polynomial_scale(&left, &g).unwrap();
    assert_value(&scaled[0], &Tower::first_closed_form());
    assert_value(&scaled[1], &(real(1) + root_of(2)));
}

/// Eliminate both extension generators from t−g₂ and check the result at its independently built root.
#[test]
fn polynomial_projection_eliminates_every_generator() {
    let tower = Tower::new();
    // t - g2 has the projected norm whose root set contains g2.
    let g2 = generator(&tower.second);
    let one = tower.second.constant(Real::one()).unwrap();
    let (base, projection) =
        recursive_quadratic_polynomial_projection(&[g2.scale(&real(-1)).unwrap(), one]).unwrap();
    assert!(Arc::ptr_eq(&base, &base_arc(&tower.base)));
    // Rank-zero base: the projection has one free output axis.
    assert_eq!(projection.dimensions().len(), 1);
    let root = Tower::second_closed_form();
    // Squaring twice gives t⁴ = 1+√2. At zero its eliminated
    // relation (t⁴−1)²−2 is nonzero, even if projection repeats a factor.
    assert!(matches!(
        strict_sign(&projection.coefficients()[0]),
        Some(RealSign::Positive | RealSign::Negative)
    ));
    let value = Real::eval_poly(projection.coefficients(), &root);
    assert_real_eq(&value, &Real::zero());
    // Mixed fields, mixed kinds and empty inputs are refused.
    let lifted = tower.second.lift(&generator(&tower.first)).unwrap();
    assert!(
        recursive_quadratic_polynomial_projection(&[
            lifted.clone(),
            generator(&Tower::new().second),
        ])
        .is_err_and(|reason| reason == hypersolve::classification::UncertaintyReason::Unsupported)
    );
    assert!(
        recursive_quadratic_polynomial_projection(&[
            int_value(&tower.base, [1, 0, 0, 0]),
            int_value(&quadratic_base(2, 3), [1, 0, 0, 0]),
        ])
        .is_err_and(|reason| reason == hypersolve::classification::UncertaintyReason::Unsupported)
    );
    assert!(
        recursive_quadratic_polynomial_projection(&[lifted, int_value(&tower.base, [1, 0, 0, 0]),])
            .is_err_and(
                |reason| reason == hypersolve::classification::UncertaintyReason::Unsupported
            )
    );
    assert!(
        recursive_quadratic_polynomial_projection(&[
            int_value(&tower.base, [1, 0, 0, 0]),
            tower.first.constant(real(1)).unwrap(),
        ])
        .is_err_and(|reason| reason == hypersolve::classification::UncertaintyReason::Unsupported)
    );
    assert!(
        recursive_quadratic_polynomial_projection(&[]).is_err_and(
            |reason| reason == hypersolve::classification::UncertaintyReason::Unsupported
        )
    );
}

/// Use x=y=√2 to show that a nonzero stored tensor xy−2 contributes zero to the radical term.
#[test]
fn exact_witnesses_skip_coefficients_that_vanish_at_duplicate_axes() {
    // Two copies of the same selected root x = y = sqrt2: the radical
    // coefficient x*y - 2 is not stored as zero but vanishes at the tuple.
    let field = support::decided(RecursiveQuadraticField::base(
        vec![sqrt_two_root(), sqrt_two_root()],
        constant_tensor(2, real(3)),
        constant_tensor(2, real(5)),
    ))
    .unwrap();
    let vanishing =
        DenseTensorPolynomial::try_new(vec![2, 2], vec![real(-2), real(0), real(0), real(1)])
            .unwrap();
    let value = RecursiveQuadraticValue::from_base(
        base_arc(&field),
        TwoSquareRootExpression {
            rational: constant_tensor(2, real(1)),
            first: vanishing,
            second: constant_tensor(2, real(0)),
            product: constant_tensor(2, real(0)),
        },
    )
    .unwrap();
    assert_value(&value, &real(1));
    assert_sign(value.sign(&TestContext::strict()), RealSign::Positive);
}

/// Remove the common positive rational factor, preserve the projective cross product and keep primitive inputs shared.
#[test]
fn normalize_positive_scale_removes_common_rational_content() {
    let field = quadratic_base(2, 3);
    let mut values = vec![
        int_value(&field, [4, 6, 0, -2]),
        int_value(&field, [8, 0, 10, 0]),
    ];
    let original = values.clone();
    RecursiveQuadraticValue::normalize_positive_scale(&mut values).unwrap();
    assert_value(&values[0], &base_closed_form(2, 3, [2, 3, 0, -1]));
    assert_value(&values[1], &base_closed_form(2, 3, [4, 0, 5, 0]));
    // The common factor is positive: signs and ratios are preserved.
    let ratio_before = (original[0]
        .exact_real_value_with_retained_witnesses()
        .unwrap()
        * values[1]
            .exact_real_value_with_retained_witnesses()
            .unwrap())
        - original[1]
            .exact_real_value_with_retained_witnesses()
            .unwrap()
            * values[0]
                .exact_real_value_with_retained_witnesses()
                .unwrap();
    assert_real_eq(&ratio_before, &Real::zero());

    // A primitive tuple is left untouched, including its identities.
    let mut primitive = vec![
        int_value(&field, [1, 2, 0, 0]),
        int_value(&field, [3, 0, 0, 1]),
    ];
    let identities = primitive.clone();
    RecursiveQuadraticValue::normalize_positive_scale(&mut primitive).unwrap();
    for (value, identity) in primitive.iter().zip(identities) {
        assert!(value.shares_storage(&identity));
    }
    // An all-zero tuple and an irrational coefficient decline atomically.
    let mut zeros = vec![field.constant(Real::zero()).unwrap()];
    RecursiveQuadraticValue::normalize_positive_scale(&mut zeros).unwrap();
    assert!(zeros[0].is_coefficientwise_stored_zero());
    let irrational = base_value(&field, [root_of(5), real(2), real(0), real(0)]);
    let mut opaque = vec![irrational.clone(), int_value(&field, [2, 0, 0, 0])];
    RecursiveQuadraticValue::normalize_positive_scale(&mut opaque).unwrap();
    assert!(opaque[0].shares_storage(&irrational));
}

/// Rescale a cached radical expression and preserve sharing between its two occurrences in the normalized tuple.
#[test]
fn normalize_positive_scale_rescales_towers_shared_values_and_witnesses() {
    let tower = Tower::new();
    let shared = tower
        .first
        .element(
            int_value(&tower.base, [6, 0, 0, 0]),
            int_value(&tower.base, [0, 3, 0, 0]),
        )
        .unwrap();
    // Retain a witness before normalization so it is rescaled, not dropped.
    assert_value(
        &shared,
        &(real(6) + real(3) * root_of(2) * Tower::first_closed_form()),
    );
    let mut values = vec![
        shared.clone(),
        shared.clone(),
        tower.first.constant(real(9)).unwrap(),
    ];
    RecursiveQuadraticValue::normalize_positive_scale(&mut values).unwrap();
    let expected = real(2) + root_of(2) * Tower::first_closed_form();
    assert!(values[0].cached_real_witness().is_some());
    assert_value(&values[0], &expected);
    assert_value(&values[1], &expected);
    assert_value(&values[2], &real(3));
    // Shared inputs remain shared after the rebuild.
    assert!(values[0].shares_storage(&values[1]));
}

/// Publish √(1+√2)/2, enclose it and compare exact projective values with nearby rationals and equality.
#[test]
fn projective_scalars_publish_and_order_exact_quotients() {
    let policy = TestContext::strict();
    let tower = Tower::new();
    let scalar = RecursiveQuadraticProjectiveScalar {
        numerator: generator(&tower.first),
        denominator: tower.first.constant(real(2)).unwrap(),
    };
    let expected = (Tower::first_closed_form() / real(2)).unwrap();
    assert_real_eq(&scalar.exact_real_value().unwrap(), &expected);
    let interval = scalar.interval(8).unwrap();
    assert_encloses(&interval, &expected);
    let Classification::Decided(represented) = scalar.represented_value(&policy).unwrap() else {
        panic!("an exact quotient is representable");
    };
    assert_real_eq(represented.exact_point_witness().unwrap(), &expected);
    for (value, ordering) in [
        (fraction(3, 4), std::cmp::Ordering::Greater),
        (fraction(4, 5), std::cmp::Ordering::Less),
    ] {
        assert_eq!(
            scalar.order_to_real(&value, &policy).unwrap(),
            Classification::Decided(ordering)
        );
    }
    // Check equality with the original denominator and with unit weight.
    assert_eq!(
        scalar.order_to_real(&expected, &policy).unwrap(),
        Classification::Decided(std::cmp::Ordering::Equal)
    );
    let self_order = RecursiveQuadraticProjectiveScalar {
        numerator: generator(&tower.first),
        denominator: tower.first.constant(Real::one()).unwrap(),
    };
    assert_eq!(
        self_order
            .order_to_real(&Tower::first_closed_form(), &policy)
            .unwrap(),
        Classification::Decided(std::cmp::Ordering::Equal)
    );
}

/// Check distinct outcomes for field mismatch and a nonpositive projective denominator.
#[test]
fn projective_scalars_reject_mismatched_fields_and_nonpositive_denominators() {
    let policy = TestContext::strict();
    let tower = Tower::new();
    let mismatched = RecursiveQuadraticProjectiveScalar {
        numerator: generator(&tower.first),
        denominator: tower.base.constant(real(1)).unwrap(),
    };
    assert_eq!(
        mismatched.represented_value(&policy).unwrap(),
        Classification::Uncertain(UncertaintyReason::Unsupported)
    );
    for denominator in [real(0), real(-1)] {
        let invalid = RecursiveQuadraticProjectiveScalar {
            numerator: generator(&tower.first),
            denominator: tower.first.constant(denominator).unwrap(),
        };
        assert!(matches!(
            invalid.represented_value(&policy),
            Err(TestError::Field(_))
        ));
    }
    assert!(mismatched.order_to_real(&real(1), &policy).is_err());
}

/// All projective queries must reject a public pair outside the positive-denominator chart.
#[test]
fn projective_order_cannot_certify_a_zero_or_negative_denominator() {
    let field = quadratic_base(2, 3);
    for policy in [TestContext::strict(), TestContext::approximate()] {
        for denominator in [0, -1] {
            let scalar = RecursiveQuadraticProjectiveScalar {
                numerator: field.constant(real(1)).unwrap(),
                denominator: field.constant(real(denominator)).unwrap(),
            };
            assert!(matches!(
                scalar.order_to_real(&real(0), &policy),
                Err(TestError::Field(_))
            ));
            assert_eq!(policy.approximations(), 0);
        }
    }
}

/// A raw pair cannot publish a quotient witness or interval across unrelated fields
/// or from a denominator outside its chart.
#[test]
fn projective_witness_and_enclosure_check_the_public_pair() {
    let field = quadratic_base(2, 3);
    let other = quadratic_base(3, 5);
    for denominator in [
        field.constant(real(-1)),
        field.constant(real(0)),
        other.constant(real(2)),
    ] {
        let scalar = RecursiveQuadraticProjectiveScalar {
            numerator: field.constant(real(1)).unwrap(),
            denominator: denominator.unwrap(),
        };
        assert!(matches!(
            scalar.interval(8),
            Err(hypersolve::classification::UncertaintyReason::Unsupported)
        ));
        assert!(scalar.exact_real_value().is_none());
    }
}

/// Publish (∛2+1)/3 through its relation and isolator and order it against two rational thresholds.
#[test]
fn projective_scalars_over_selected_axes_publish_through_projection() {
    let policy = TestContext::strict();
    let field = support::decided(RecursiveQuadraticField::base(
        vec![cube_root_two()],
        constant_tensor(1, real(1)),
        constant_tensor(1, real(1)),
    ))
    .unwrap();
    let cube = decided(field.retained_root_value(&cube_root_two())).unwrap();
    let scalar = RecursiveQuadraticProjectiveScalar {
        numerator: cube.add(&field.constant(real(1)).unwrap()).unwrap(),
        denominator: field.constant(real(3)).unwrap(),
    };
    // A selected axis without a witness cannot bypass root publication.
    assert!(scalar.exact_real_value().is_none());
    let expected = ((cube_root_two_real() + real(1)) / real(3)).unwrap();
    assert_encloses(&scalar.interval(16).unwrap(), &expected);
    let Classification::Decided(represented) = scalar.represented_value(&policy).unwrap() else {
        panic!("the projected image is representable");
    };
    // The published root passes STRICT validation, satisfies its own
    // defining polynomial at the independently computed closed form, and
    // isolates it.
    assert_eq!(
        hypersolve::validate_algebraic_root_representation(
            &represented,
            hyperlimit::PredicatePolicy::STRICT
        )
        .status,
        hypersolve::AlgebraicRootValidationStatus::Valid
    );
    let residual = Real::eval_poly(&represented.polynomial_coefficients, &expected);
    assert_real_eq(&residual, &Real::zero());
    assert_encloses(
        &hypersolve::RealInterval {
            lower: represented.interval.lower.clone(),
            upper: represented.interval.upper.clone(),
        },
        &expected,
    );
    assert_eq!(
        scalar.order_to_real(&fraction(3, 4), &policy).unwrap(),
        Classification::Decided(std::cmp::Ordering::Greater)
    );
    assert_eq!(
        scalar.order_to_real(&fraction(4, 5), &policy).unwrap(),
        Classification::Decided(std::cmp::Ordering::Less)
    );
}

/// Compare signs in the rank-zero base with closed forms, including cancellation of the product generator.
#[test]
fn base_values_over_an_empty_tuple_sign_from_their_closed_forms() {
    let policy = TestContext::strict();
    let field = quadratic_base(2, 3);
    for parts in [[1, 2, -1, 3], [0, 0, 0, 0], [-5, 1, 1, 1], [5, -2, -1, 0]] {
        let value = int_value(&field, parts);
        let expected = strict_sign(&base_closed_form(2, 3, parts)).unwrap();
        assert_sign(value.sign(&policy), expected);
    }
    // sqrt6 - sqrt2*sqrt3 = 0.
    let cancelling = int_value(&field, [0, 0, 0, 1])
        .subtract(
            &int_value(&field, [0, 1, 0, 0])
                .multiply(&int_value(&field, [0, 0, 1, 0]))
                .unwrap(),
        )
        .unwrap();
    assert_sign(cancelling.sign(&policy), RealSign::Zero);
}

/// Reject a stale validity flag before an off-equation point can be cached
/// as the field coordinate or substituted into a later radical expression.
#[test]
fn base_replays_each_selected_point_before_retaining_its_witness() {
    let mut stale = cube_root_two();
    stale.interval.exact_root = Some(real(1));
    assert!(stale.is_valid());
    assert!(!stale.has_valid_local_evidence());
    let one = constant_tensor(2, real(1));
    assert!(
        support::decided(RecursiveQuadraticField::base(
            vec![sqrt_two_root(), stale],
            one.clone(),
            one
        ))
        .is_none()
    );
}

/// Fixture isolators for x²−1 must exclude a lower-endpoint root and reject
/// intervals containing zero or two roots before a sign test can consume them.
#[test]
fn fixture_root_selections_require_one_owned_root() {
    let select = |lo, hi| selected_root(vec![real(-1), real(0), real(1)], real(lo), real(hi), 9);
    for (lower, upper) in [(-2, 2), (2, 3)] {
        assert!(select(lower, upper).is_none());
    }
    let positive = select(-1, 1).expect("the lower endpoint is excluded");
    assert_eq!(
        hypersolve::represented_strict_sign(&positive),
        Classification::Decided(RealSign::Positive)
    );
}

/// The product radicand 2⁶²·16 exceeds i64 even though its square root 2³³
/// and both input radicands fit. Check the scalar oracle and field product.
#[test]
fn base_product_oracle_keeps_wide_integer_radicands_exact() {
    let parts = [0, 0, 0, 1];
    let expected = real(1_i64 << 33);
    assert_real_eq(&base_closed_form(1_i64 << 62, 16, parts), &expected);
    assert_value(
        &int_value(&quadratic_base(1_i64 << 62, 16), parts),
        &expected,
    );
}

/// Equal exact scalar witnesses do not make independent towers interchangeable.
#[test]
fn cross_base_witness_equality_does_not_authorize_field_arithmetic() {
    let left = quadratic_base(2, 3);
    let right = quadratic_base(2, 3);
    let a = int_value(&left, [1, 2, 3, 4]);
    let b = int_value(&right, [1, 2, 3, 4]);
    assert!(!left.same_field(&right));
    assert!(a.is_stored_equivalent_to(&b));
    assert!(b.is_stored_equivalent_to(&a));
    assert!(
        a.add(&b).is_err_and(
            |reason| reason == hypersolve::classification::UncertaintyReason::Unsupported
        )
    );
    assert!(
        right.lift(&a).is_err_and(
            |reason| reason == hypersolve::classification::UncertaintyReason::Unsupported
        )
    );
    assert!(
        right
            .embed_value(&a, &[])
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
    let moved = a.rebased_to_equivalent_base(base_arc(&right), &[]).unwrap();
    assert!(moved.subtract(&b).unwrap().is_structurally_zero());
}

/// Carry both coefficients of a nested generator across an independently
/// allocated base and reuse the resulting value in target arithmetic.
#[test]
fn direct_embedding_consumes_rebased_tower_correspondences() {
    let source = Tower::new();
    let target_base = quadratic_base(2, 3);
    let (target, map) = source
        .second
        .rebased_to_equivalent_base(base_arc(&target_base))
        .unwrap();
    let value = source
        .second
        .element(
            generator(&source.first).scale(&real(3)).unwrap(),
            source
                .first
                .lift(&int_value(&source.base, [0, 1, 0, 0]))
                .unwrap(),
        )
        .unwrap();
    let moved = target.embed_value(&value, &map).unwrap();
    assert!(moved.field().same_field(&target));
    let expected = real(3) * Tower::first_closed_form() + root_of(2) * Tower::second_closed_form();
    assert_value(&moved, &expected);
    let replay = value
        .rebased_to_equivalent_base(base_arc(&target), &map)
        .unwrap();
    assert!(moved.subtract(&replay).unwrap().is_structurally_zero());
    assert!(
        target
            .embed_value(&value, &map[..1])
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
    assert!(
        target
            .embed_value(&value, &map[1..])
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
    let mut reversed = map;
    reversed.reverse();
    assert!(
        target
            .embed_value(&value, &reversed)
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
    reversed.reverse();
    let (_, mut alternate) = source
        .second
        .extension_embeddings_to_equivalent_tower(&Tower::new().second)
        .unwrap();
    reversed[1] = alternate.pop().unwrap();
    assert!(
        target
            .embed_value(&value, &reversed)
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
    assert!(
        target
            .embed_value(&generator(&source.first), &reversed)
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
}

/// The explicit prefix transports base and generator values into a
/// deeper tower without authorizing unrelated bases or a new radicand.
#[test]
fn direct_embedding_checks_the_equivalent_prefix_before_lifting() {
    let source = Tower::new();
    let target = Tower::new();
    let (_, map) = source
        .first
        .extension_embeddings_to_equivalent_tower(&target.second)
        .unwrap();
    let base_value = int_value(&source.base, [1, 2, 3, 4]);
    let moved = target.second.embed_value(&base_value, &map).unwrap();
    assert!(moved.field().same_field(&target.second));
    assert_value(&moved, &base_closed_form(2, 3, [1, 2, 3, 4]));
    let root = generator(&source.first);
    let image = target.second.embed_value(&root, &map).unwrap();
    assert_value(&image, &Tower::first_closed_form());
    let square = image.square().unwrap();
    let expected = target
        .second
        .lift(&int_value(&target.base, [1, 1, 0, 0]))
        .unwrap();
    assert!(square.subtract(&expected).unwrap().is_structurally_zero());
    assert!(
        target
            .second
            .embed_value(&int_value(&quadratic_base(2, 3), [1, 2, 3, 4]), &map)
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
    let different = target
        .base
        .extension(int_value(&target.base, [2, 1, 0, 0]))
        .unwrap();
    assert!(
        source
            .first
            .extension_embeddings_to_equivalent_tower(&different)
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
    assert!(
        different
            .embed_value(&root, &map)
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
    assert!(
        different
            .embed_value(&base_value, &map)
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
    assert!(target.second.embed_value(&root, &map).is_ok());
}

/// Move an unwitnessed cubic axis and its positive square root as one
/// selection. A different cubic with the same isolating bounds cannot replace it.
#[test]
fn direct_embedding_preserves_the_selected_cubic_under_a_generator() {
    let build = |axis| {
        support::decided(RecursiveQuadraticField::base(
            vec![axis],
            constant_tensor(1, real(2)),
            constant_tensor(1, real(3)),
        ))
        .unwrap()
    };
    let source_base = build(cube_root_two());
    let c = decided(source_base.retained_root_value(&cube_root_two())).unwrap();
    let source = source_base.extension(c.clone()).unwrap();
    let target_base = build(cube_root_two());
    let (target, map) = source
        .rebased_to_equivalent_base(base_arc(&target_base))
        .unwrap();
    let foreign = build(cube_root_three());
    let other = foreign
        .extension(decided(foreign.retained_root_value(&cube_root_three())).unwrap())
        .unwrap();
    assert!(
        source
            .extension_embeddings_to_equivalent_tower(&other)
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
    let root = generator(&source);
    assert!(
        other
            .embed_value(&root, &map)
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
    assert!(
        other
            .embed_value(&c, &map)
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
    let moved = target.embed_value(&root, &map).unwrap();
    assert!(moved.exact_real_value_with_retained_witnesses().is_none());
    let axis = target.embed_value(&c, &map).unwrap();
    assert!(
        moved
            .square()
            .unwrap()
            .subtract(&axis)
            .unwrap()
            .is_structurally_zero()
    );
    let cube = axis.square().unwrap().multiply(&axis).unwrap();
    assert!(
        cube.subtract(&target.constant(real(2)).unwrap())
            .unwrap()
            .is_structurally_zero()
    );
    for policy in [TestContext::strict(), TestContext::approximate()] {
        assert_sign(moved.sign(&policy), RealSign::Positive);
        assert_eq!(policy.approximations(), 0);
    }
}

/// A refinement of the selected cube root remains the original coordinate,
/// even after the interval endpoints cease to match the stored representation.
#[test]
fn source_union_reuses_a_refined_cubic_coordinate() {
    let source = cube_root_two();
    let field = decided(RecursiveQuadraticField::base(
        vec![source.clone()],
        constant_tensor(1, real(1)),
        constant_tensor(1, real(1)),
    ))
    .unwrap();
    let refined = base_arc(&field).source_box(8).unwrap();
    assert_ne!(refined[0].interval, source.interval);
    let (axes, left, right) = decided(recursive_quadratic_source_union(
        std::slice::from_ref(&source),
        &refined,
    ));
    assert_eq!(left, right);
    assert_eq!(axes.len(), 1);
    let imported = decided(field.retained_root_value(&refined[0])).unwrap();
    let original = decided(field.retained_root_value(&source)).unwrap();
    assert!(imported.subtract(&original).unwrap().is_structurally_zero());
}

/// The only real root of 257³x³ − 1 is 1/257. Its denominator is outside
/// the bounded rational proposal search. A separately proved point can
/// still supply this same coordinate and must survive either input order.
#[test]
fn source_union_preserves_a_late_point_beyond_the_compaction_search() {
    let root = selected_root(
        vec![real(-1), real(0), real(0), real(257_i64.pow(3))],
        real(0),
        real(1),
        7,
    )
    .unwrap();
    let point = fraction(1, 257);
    let mut proved = root.clone();
    proved.interval.exact_root = Some(point.clone());
    assert!(proved.has_valid_local_evidence());
    let field = |source| {
        decided(RecursiveQuadraticField::base(
            vec![source],
            constant_tensor(1, real(1)),
            constant_tensor(1, real(1)),
        ))
        .unwrap()
    };
    let original = field(root.clone());
    let known = field(proved.clone());
    let a = decided(original.retained_root_value(&root)).unwrap();
    let b = decided(known.retained_root_value(&proved)).unwrap();
    let tower = original
        .extension(original.constant(real(3)).unwrap())
        .unwrap();
    let lifted = decided(tower.retained_root_value(&proved)).unwrap();
    assert!(lifted.field().same_field(&tower));
    assert_value(&lifted, &point);
    assert!(
        lifted
            .subtract(&tower.lift(&a).unwrap())
            .unwrap()
            .is_structurally_zero()
    );

    let bare = std::slice::from_ref(&root);
    let witnessed = std::slice::from_ref(&proved);
    for (a, b) in [(bare, witnessed), (witnessed, bare)] {
        let (axes, left, right) = decided(recursive_quadratic_source_union(a, b));
        assert_eq!(left, right);
        assert_eq!(axes.len(), 1);
        assert_eq!(axes[0].exact_point_witness(), Some(&point));
        assert!(axes[0].has_valid_local_evidence());
        assert_eq!(axes[0].constraint_index, 7);
        assert_eq!(axes[0].symbol, root.symbol);
        assert_eq!(axes[0].interval_index, root.interval_index);
    }

    use hypersolve::selected_polynomial_field::SelectedPolynomialField;
    let first = SelectedPolynomialField::from_recursive(original.clone()).unwrap();
    let second = SelectedPolynomialField::from_recursive(known).unwrap();
    for policy in [TestContext::strict(), TestContext::approximate()] {
        for (left, right) in [(&first, &second), (&second, &first)] {
            let joined = decided(left.joined_with(right, &policy).unwrap());
            let x = joined.embed_recursive(&a).unwrap();
            let y = joined.embed_recursive(&b).unwrap();
            let base = base_arc(&x.field());
            assert_eq!(base.sources().len(), 1);
            assert_eq!(base.source_real_witnesses(), [Some(point.clone())]);
            assert!(x.subtract(&y).unwrap().is_structurally_zero());
            assert_value(&x.multiply(&y).unwrap(), &fraction(1, 257 * 257));
        }
        assert_eq!(policy.approximations(), 0);
    }
    assert_eq!(base_arc(&original).sources(), bare);
    assert_eq!(base_arc(&original).source_real_witnesses(), [None]);
    assert!(a.exact_real_value_with_retained_witnesses().is_none());
}

/// A copied validation flag cannot admit a later point off the defining cubic.
#[test]
fn source_union_rejects_a_stale_point_before_it_can_replace_an_axis() {
    let valid = cube_root_two();
    let mut stale = valid.clone();
    stale.interval.exact_root = Some(fraction(3, 2));
    assert!(stale.is_valid());
    assert!(!stale.has_valid_local_evidence());
    assert_eq!(
        recursive_quadratic_source_union(&[valid], &[stale]),
        Classification::Uncertain(UncertaintyReason::Unsupported)
    );
}

/// Constraint, symbol and isolator ordinal are independent parts of provenance.
/// The same real value under different source labels must stay traceable.
#[test]
fn source_union_preserves_each_distinct_origin() {
    let root = cube_root_two();
    let mut constraint = root.clone();
    constraint.constraint_index += 1;
    let mut symbol = root.clone();
    symbol.symbol = hypersolve::SymbolId(11);
    let mut ordinal = root.clone();
    ordinal.interval_index += 1;
    let row = [root, constraint, symbol, ordinal];
    let (axes, left, right) = decided(recursive_quadratic_source_union(&row, &row));
    assert_eq!(axes, row);
    assert_eq!(left, [0, 1, 2, 3]);
    assert_eq!(right, left);
}

/// x³ − 3x + 1 has a root in each of (0, 1] and (1, 2].
/// The wider positive isolators overlap between 3/4 and 5/4, but
/// neither root belongs to that overlap. Give both the same labels.
#[test]
fn source_union_does_not_identify_overlapping_conjugate_brackets() {
    let equation = [1, -3, 0, 1].map(real);
    let left = selected_root(equation.to_vec(), real(0), fraction(5, 4), 8).unwrap();
    let right = selected_root(equation.to_vec(), fraction(3, 4), real(2), 8).unwrap();
    let (axes, a, b) = decided(recursive_quadratic_source_union(&[left], &[right]));
    assert_eq!(axes.len(), 2);
    assert_eq!(a, [0]);
    assert_eq!(b, [1]);
}

/// The exact point 1/257 is excluded from the open left end of the
/// other selection of (257x − 1)(x³ − 2), which owns only ∛2.
#[test]
fn source_union_respects_the_excluded_endpoint_before_and_after_compaction() {
    let point = fraction(1, 257);
    let equation = [2, -514, 0, -1, 257].map(real);
    let cube = selected_root(equation.to_vec(), point.clone(), real(2), 9).unwrap();
    let mut singleton = selected_root(equation.to_vec(), real(0), point.clone(), 9).unwrap();
    singleton.interval.exact_root = Some(point);
    let pair = [cube, singleton];
    let (axes, a, b) = decided(recursive_quadratic_source_union(&pair, &pair));
    assert_eq!(axes.len(), 2);
    assert_eq!(a, [0, 1]);
    assert_eq!(b, a);
    assert!(axes[0].exact_point_witness().is_none());
    assert!(axes[1].exact_point_witness().is_some());
}

/// Direct point incidence suffices in both directions. An equation change
/// during compaction must not initiate a search by refining the isolator.
#[cfg(feature = "dispatch-trace")]
#[test]
fn source_union_point_replay_uses_only_exact_rational_comparisons() {
    use hyperreal::dispatch_trace;
    use hypersolve::work_budget::{WorkBudget, with_budget};
    let root = selected_root(
        vec![real(-1), real(0), real(0), real(257_i64.pow(3))],
        real(0),
        real(1),
        7,
    )
    .unwrap();
    let mut proved = root.clone();
    proved.interval.exact_root = Some(fraction(1, 257));
    let pair = [root, proved];
    for (a, b) in [(&pair[..1], &pair[1..]), (&pair[1..], &pair[..1])] {
        dispatch_trace::reset();
        let attempt = with_budget(WorkBudget::ZERO, || {
            dispatch_trace::with_recording(|| recursive_quadratic_source_union(a, b))
        });
        let trace = dispatch_trace::take_trace();
        let (sources, left, right) = decided(attempt.result.unwrap());
        assert_eq!(sources.len(), 1);
        assert_eq!(left, right);
        let paths: Vec<_> = trace
            .dispatch
            .iter()
            .filter(|e| e.layer == "hyperlimit" && e.operation == "compare_reals")
            .map(|e| (e.path, e.count))
            .collect();
        assert_eq!(paths, [("exact-rational", 13)]);
    }
}

/// A live linear equation with a masked nonzero residual at the supplied
/// point leaves validation open. A stored valid flag cannot decide it.
#[test]
fn source_union_keeps_unresolved_point_validation_distinct_from_refutation() {
    let mut point = selected_root(vec![real(0), real(1)], real(-1), real(1), 7).unwrap();
    point.interval.exact_root = Some(real(0));
    point.polynomial_coefficients[0] = hidden_positive();
    assert!(point.is_valid());
    assert_eq!(
        recursive_quadratic_source_union(&[], &[point]),
        Classification::Uncertain(UncertaintyReason::Predicate)
    );
}

/// An isolated positive generator squaring to two cannot name √3
/// through either direct transport method, even on a shared base.
#[test]
fn direct_generator_identity_rejects_forged_pairs() {
    let base = quadratic_base(1, 1);
    let two = base.extension(base.constant(real(2)).unwrap()).unwrap();
    let three = base.extension(base.constant(real(3)).unwrap()).unwrap();
    let root = generator(&two);
    assert!(
        root.square()
            .unwrap()
            .subtract(&two.constant(real(2)).unwrap())
            .unwrap()
            .is_structurally_zero()
    );
    assert!(
        two.extension_embeddings_to_equivalent_tower(&three)
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
    let (_, pair) = three
        .extension_embeddings_to_equivalent_tower(&three)
        .unwrap();
    assert!(
        three
            .embed_value(&root, &pair)
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
    assert!(
        root.rebased_to_equivalent_base(base_arc(&three), &pair)
            .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
    );
    for policy in [TestContext::strict(), TestContext::approximate()] {
        let (joined, map) = decided(three.joined_with(&two, &policy).unwrap()).unwrap();
        assert_eq!(joined.extension_depth(), 2);
        assert!(
            three
                .embed_value(&root, &map)
                .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
        );
        let image = joined.embed_value(&root, &map).unwrap();
        assert_value(&image, &root_of(2));
        assert_value(&image.square().unwrap(), &real(2));
        assert_eq!(policy.approximations(), 0);
    }
}

/// Reusing the proof of 2√2 = √8 must not require coordinate equality.
/// The target's generator still squares to four on its selected sheet.
#[test]
fn direct_generator_identity_reuses_a_proof_between_equivalent_bases() {
    for policy in [TestContext::strict(), TestContext::approximate()] {
        let a = quadratic_base(2, 8);
        let b = quadratic_base(2, 8);
        let source = a.extension(a.constant(real(4)).unwrap()).unwrap();
        let target = b.extension(int_value(&b, [4, 2, -1, 0])).unwrap();
        assert!(
            source
                .extension_embeddings_to_equivalent_tower(&target)
                .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
        );
        let (joined, proof) = decided(
            recursive_embed_foreign_field(&source, vec![], target.clone(), &policy).unwrap(),
        )
        .unwrap();
        assert!(joined.same_field(&target));
        let root = generator(&source);
        let image = target
            .embed_value(&root, proof.extensions())
            .expect("the certified pair transports its generator");
        assert!(
            image
                .subtract(&generator(&target))
                .unwrap()
                .is_structurally_zero()
        );
        assert_value(&image, &real(2));
        assert_value(&image.square().unwrap(), &real(4));
        assert_eq!(policy.approximations(), 0);
    }
}

/// A valid final correspondence cannot authorize a prefix drawn from
/// another source or another branch of the target. The unchanged upper
/// pair still names the requested destination in both splices.
#[test]
fn direct_generator_identity_checks_both_parent_chains() {
    let source = Tower::new();
    let target = Tower::new();
    let root = generator(&source.first);
    let (_, mut pairs) = source
        .second
        .extension_embeddings_to_equivalent_tower(&target.second)
        .unwrap();
    let (_, mut other_source) = Tower::new()
        .second
        .extension_embeddings_to_equivalent_tower(&target.second)
        .unwrap();
    let (_, mut other_target) = source
        .second
        .extension_embeddings_to_equivalent_tower(&Tower::over(target.base.clone()).second)
        .unwrap();
    for alternate in [&mut other_source, &mut other_target] {
        std::mem::swap(&mut pairs[0], &mut alternate[0]);
        assert!(
            target
                .second
                .embed_value(&root, &pairs)
                .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
        );
        assert!(
            target
                .second
                .embed_value(&source.base.constant(real(7)).unwrap(), &pairs)
                .is_err_and(|reason| reason == UncertaintyReason::Unsupported)
        );
        std::mem::swap(&mut pairs[0], &mut alternate[0]);
        let image = target.second.embed_value(&root, &pairs).unwrap();
        assert_value(&image, &Tower::first_closed_form());
    }
}

/// A replayed chain already carries its generator equalities. Copying
/// the top generator to its target requires no new scalar decisions.
#[test]
#[cfg(feature = "dispatch-trace")]
fn direct_generator_identity_replay_avoids_new_predicates() {
    use hyperreal::dispatch_trace;
    use hypersolve::work_budget::{WorkBudget, with_budget};
    let source = Tower::new();
    let target = Tower::new();
    let (_, pairs) = source
        .second
        .extension_embeddings_to_equivalent_tower(&target.second)
        .unwrap();
    let root = generator(&source.second);
    dispatch_trace::reset();
    let image = with_budget(WorkBudget::ZERO, || {
        dispatch_trace::with_recording(|| target.second.embed_value(&root, &pairs))
    });
    let trace = dispatch_trace::take_trace();
    assert_eq!(trace.dispatch.len(), 0, "{trace:?}");
    assert_value(
        &image.result.unwrap().unwrap(),
        &Tower::second_closed_form(),
    );
}

/// A positive cubic tail makes the degree odd. A rounded zero would
/// spuriously certify the quadratic prefix as an exact square.
#[test]
fn polynomial_square_root_never_trims_by_terminal_sign() {
    for policy in [TestContext::strict(), TestContext::approximate()] {
        let coefficients = [real(1), real(2), real(1), hidden_positive()];
        assert_eq!(
            polynomial_square_root(&coefficients, &policy).unwrap(),
            Classification::Uncertain(UncertaintyReason::RealSign)
        );
        assert_eq!(policy.approximations(), 0);
    }
}

/// Check the inner decision before the cancelled scope discards its result.
/// Cancelling a proof leaves the coefficients available for a fresh replay.
#[test]
fn polynomial_square_root_observes_cancellation_before_publishing() {
    use hypersolve::work_budget::{CancellationToken, WorkBudget, with_cancellable_budget};
    let token = CancellationToken::new();
    token.cancel();
    for policy in [TestContext::strict(), TestContext::approximate()] {
        let prove = || polynomial_square_root(&[real(1), real(2), real(1)], &policy).unwrap();
        let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            assert_eq!(
                prove(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert!(stopped.result.is_err());
        assert_eq!(decided(prove()), Some(vec![real(1), real(1)]));
        assert_eq!(policy.approximations(), 0);
    }
}

/// Missing pivot, unknown ratio and unresolved replay cannot disprove
/// proportionality. A later pivot still permits a complete exact replay.
#[test]
fn dense_scale_distinguishes_unresolved_coefficients_from_zero() {
    let unit = axis_tensor(&[real(1)]);
    let unknown = axis_tensor(&[hidden_positive()]);
    let mixed = axis_tensor(&[real(1), hidden_positive()]);
    for (value, reference) in [(&unit, &unknown), (&unknown, &unit), (&mixed, &unit)] {
        assert_eq!(
            dense_exact_positive_scale(value, reference),
            Classification::Uncertain(UncertaintyReason::RealSign)
        );
        assert_eq!(
            dense_positive_square_root_scale(value, reference),
            Classification::Uncertain(UncertaintyReason::RealSign)
        );
    }
    let late = axis_tensor(&[hidden_positive(), real(1)]);
    assert_eq!(
        decided(dense_exact_positive_scale(&late, &late)),
        Some(real(1))
    );
}

/// An independently authored repeat has the same positive scalar value
/// but a distinct coordinate. Lookup keeps the earliest basis element.
#[test]
fn retained_generator_chooses_the_oldest_matching_square() {
    let base = quadratic_base(2, 3);
    assert!(decided(base.extension_generator()).is_none());
    let square = base.constant(real(5)).unwrap();
    let first = base.extension(square.clone()).unwrap();
    let repeat = first.extension(first.constant(real(5)).unwrap()).unwrap();
    let latest = decided(repeat.extension_generator()).unwrap();
    let (a, b) = latest.extension_coefficients().unwrap();
    assert!(a.is_coefficientwise_stored_zero());
    assert!(b.is_coefficientwise_stored_one());
    for query in [square.clone(), repeat.lift(&square).unwrap()] {
        let root = decided(repeat.retained_positive_square_root(&query)).unwrap();
        assert!(root.field().same_field(&repeat));
        let (retained, radical) = root.extension_coefficients().unwrap();
        assert!(radical.is_coefficientwise_stored_zero());
        let (a, b) = retained.extension_coefficients().unwrap();
        assert!(a.is_coefficientwise_stored_zero());
        assert!(b.is_coefficientwise_stored_one());
        assert_value(&root, &root_of(5));
    }
    assert!(decided(repeat.retained_positive_square_root(&latest)).is_none());
}

/// A cancelled query must publish neither a miss nor a partially
/// constructed generator. Both base and extension remain reusable.
#[test]
fn retained_generator_cancellation_preserves_the_original_tower() {
    use hypersolve::work_budget::{CancellationToken, WorkBudget, with_cancellable_budget};
    let base = quadratic_base(2, 3);
    let handle = base_arc(&base);
    let square = base.constant(real(5)).unwrap();
    let field = base.extension(square.clone()).unwrap();
    let token = CancellationToken::new();
    token.cancel();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        let reason = UncertaintyReason::BudgetExhausted;
        for result in [
            field.retained_positive_square_root(&square),
            base.retained_positive_square_root(&square),
            field.extension_generator(),
        ] {
            assert!(matches!(result, Classification::Uncertain(r) if r == reason));
        }
        assert!(
            matches!(recursive_quadratic_base_generator(&handle, false), Classification::Uncertain(r) if r == reason)
        );
    });
    assert!(stopped.result.is_err());
    assert_value(
        &decided(field.retained_positive_square_root(&square)).unwrap(),
        &root_of(5),
    );
    assert_value(&decided(field.extension_generator()).unwrap(), &root_of(5));
    assert_value(
        &decided(recursive_quadratic_base_generator(&handle, false)),
        &root_of(3),
    );
}
