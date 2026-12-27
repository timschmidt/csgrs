//! Refuse selected polynomial storage during arithmetic, normalization and exact replay.

use super::*;
use hypersolve::ordered_field_roots::OrderedFieldPolynomialContext;
use hypersolve::recursive_quadratic_field::{RecursiveQuadraticField, RecursiveQuadraticValue};
use hypersolve::selected_polynomial_field::{
    SelectedPolynomialArithmeticError, SelectedPolynomialContext, SelectedPolynomialDefinition,
    SelectedPolynomialError, SelectedPolynomialField, SelectedPolynomialValue,
};

/// Represent rational coefficients without introducing any source axes.
fn native() -> RecursiveQuadraticField {
    let unit = support::tensor(&[], vec![Real::one()]);
    support::decided(RecursiveQuadraticField::base(vec![], unit.clone(), unit)).unwrap()
}

/// Select the unique root of the supplied ascending equation in the open interval (1, 2).
fn selected(coefficients: &[i64]) -> SelectedPolynomialField {
    let base = SelectedPolynomialField::from_recursive(native());
    let row = ints(coefficients)
        .into_iter()
        .map(|n| base.constant(n).unwrap())
        .collect();
    support::decided(
        base.select(row, 1.into(), 2.into(), &Context::strict())
            .unwrap(),
    )
}

/// Check the exact signed difference in the retained field.
fn check(value: &SelectedPolynomialValue, expected: i64, policy: &Context) {
    let constant = value.field().constant(expected.into()).unwrap();
    let residual = value.subtract(&constant).unwrap();
    assert_eq!(
        support::decided(residual.sign(policy).unwrap()),
        RealSign::Zero
    );
}

/// Refuse the two-term numerator that gives the selected generator its coordinates.
#[test]
fn selected_generator_reservation() {
    let field = selected(&[-2, 0, 0, 1]);
    let failure = refuse_row::<SelectedPolynomialValue, _>(2, || field.generator());
    assert_eq!(
        failure.unwrap_err(),
        SelectedPolynomialArithmeticError::StorageUnavailable
    );
    let x = field.generator().unwrap();
    check(
        &x.multiply(&x).unwrap().multiply(&x).unwrap(),
        2,
        &Context::strict(),
    );
}

/// Refuse the final unit denominator copy in a scalar product. Retry with the same x.
#[test]
fn selected_scale_reservation() {
    let x = selected(&[-2, 0, 0, 1]).generator().unwrap();
    let failure = refuse_final_row::<SelectedPolynomialValue, _>(1, || x.scale(&Real::from(3)));
    assert_eq!(
        failure.unwrap_err(),
        SelectedPolynomialArithmeticError::StorageUnavailable
    );
    let y = x.scale(&Real::from(3)).unwrap();
    check(
        &y.multiply(&y).unwrap().multiply(&y).unwrap(),
        54,
        &Context::strict(),
    );
}

/// Stop on the native coefficient workspace while constructing the parent unit.
/// Use the longer equation to refuse the monic relation itself in the Bézout pass.
#[test]
fn selected_inverse_reservation() {
    for equation in [&[-2, 0, 0, 1][..], &[-2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1]] {
        let field = selected(equation);
        let x = field.generator().unwrap();
        let one = field.constant(Real::one()).unwrap();
        for mode in [support::Mode::Strict, support::Mode::Approximate] {
            let policy = Context::new(mode, support::Authority::Defer, false);
            let divide = || one.divide(&x, &policy).unwrap();
            let failure = refuse_row::<SelectedPolynomialValue, _>(equation.len(), divide);
            assert_eq!(
                support::uncertain(failure),
                UncertaintyReason::StorageUnavailable
            );
            let inverse = support::decided(divide());
            check(&inverse.multiply(&x).unwrap(), 1, &policy);
            assert_eq!(policy.policy.observed.get(), 0);
        }
    }
}

/// Refuse the replacement tuple after computing its primitive coefficients.
/// Retry must preserve aliasing and remove exactly the common positive factor six.
#[test]
fn native_normalization_is_atomic() {
    let field = native();
    let a = field.constant(6.into()).unwrap();
    let b = field.constant((-12).into()).unwrap();
    let original = [&a, &b, &a, &a, &b, &a, &b, &a, &b, &a, &b];
    let mut values = original.map(Clone::clone);
    let failure = refuse_row::<RecursiveQuadraticValue, _>(values.len(), || {
        RecursiveQuadraticValue::normalize_positive_scale(&mut values)
    });
    assert!(failure.is_err());
    assert!(
        values
            .iter()
            .zip(original)
            .all(|(value, source)| value.shares_storage(source))
    );
    RecursiveQuadraticValue::normalize_positive_scale(&mut values).unwrap();
    assert!(values[0].shares_storage(&values[2]));
    assert!(values[0].is_stored_equivalent_to(&field.constant(1.into()).unwrap()));
    assert!(values[1].is_stored_equivalent_to(&field.constant((-2).into()).unwrap()));
}

/// Refuse the lifted tuple directly and behind the root counter's working copy.
/// Retry must prove both roots of 6(t²−2) with no approximate sign decisions.
#[test]
fn normalization_stops_root_count() {
    let field = selected(&[-2, 0, 0, 1]);
    let mut row = ints(&[-12, 0, 6, 0, 0, 0, 0, 0, 0, 0, 0])
        .into_iter()
        .map(|n| field.constant(n).unwrap())
        .collect::<Vec<_>>();
    for mode in [support::Mode::Strict, support::Mode::Approximate] {
        let policy = Context::new(mode, support::Authority::Defer, false);
        let mut context = SelectedPolynomialContext {
            field: field.clone(),
            policy: &policy,
        };
        let failure = refuse_row::<SelectedPolynomialValue, _>(row.len(), || {
            context.normalize_positive_scale(&mut row)
        });
        assert!(matches!(
            failure,
            Err(SelectedPolynomialError::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        check(&row[0], -12, &policy);
        check(&row[2], 6, &policy);
        let mut count =
            || hypersolve::ordered_field_count_roots(&row, &(-2).into(), &2.into(), &mut context);
        let failure = refuse_matching_row::<SelectedPolynomialValue, _>(row.len(), 1, &mut count);
        assert!(matches!(
            failure,
            Err(SelectedPolynomialError::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        assert_eq!(count().unwrap(), Some(2));
        assert_eq!(policy.policy.observed.get(), 0);
    }
}

/// Reject the final output list after validating the graph, then replay all references
/// and check the original cubic relation and positive selector.
#[test]
fn selected_replay_output_reservation() {
    let field = selected(&[-2, 0, 0, 1]);
    let x = field.generator().unwrap();
    let graph = SelectedPolynomialDefinition::from_values(&vec![x; 11], 1000).unwrap();
    let policy = Context::strict();
    let replay = || graph.replay(1000, &policy).unwrap();
    let failure = refuse_final_row::<SelectedPolynomialValue, _>(11, replay);
    assert_eq!(
        support::uncertain(failure),
        UncertaintyReason::StorageUnavailable
    );
    let values = support::decided(replay());
    assert_eq!(values.len(), 11);
    for value in values {
        assert_eq!(
            support::decided(value.sign(&policy).unwrap()),
            RealSign::Positive
        );
        check(
            &value.multiply(&value).unwrap().multiply(&value).unwrap(),
            2,
            &policy,
        );
    }
}

/// At √2 the divisor t²−5 is −3, even though it vanishes at two other roots
/// of the retained quartic. A local reciprocal needs a positive denominator.
#[test]
fn negative_local_reciprocal_keeps_its_sheet() {
    let field = selected(&[10, 0, -7, 0, 1]);
    let x = field.generator().unwrap();
    let divisor = x
        .multiply(&x)
        .unwrap()
        .subtract(&field.constant(5.into()).unwrap())
        .unwrap();
    let unit = field.constant(1.into()).unwrap();
    for mode in [support::Mode::Strict, support::Mode::Approximate] {
        let policy = Context::new(mode, support::Authority::Defer, false);
        let inverse = support::decided(unit.divide(&divisor, &policy).unwrap());
        assert_eq!(
            support::decided(inverse.sign(&policy).unwrap()),
            RealSign::Negative
        );
        check(&inverse.scale(&3.into()).unwrap(), -1, &policy);
        check(&inverse.multiply(&divisor).unwrap(), 1, &policy);
        assert_eq!(policy.policy.observed.get(), 0);
    }
}
