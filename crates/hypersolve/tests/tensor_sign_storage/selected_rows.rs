//! Refuse selected polynomial storage during arithmetic, normalization and exact replay.

use super::*;
use hypersolve::ordered_field_roots::OrderedFieldPolynomialContext;
use hypersolve::recursive_quadratic_field::{RecursiveQuadraticField, RecursiveQuadraticValue};
use hypersolve::selected_polynomial_field::{
    SelectedPolynomialArithmeticError, SelectedPolynomialContext, SelectedPolynomialDefinition,
    SelectedPolynomialError, SelectedPolynomialField, SelectedPolynomialValue,
};

/// Represent rational coefficients without introducing any source axes.
pub(super) fn native() -> RecursiveQuadraticField {
    let unit = support::tensor(&[], vec![Real::one()]);
    support::decided(RecursiveQuadraticField::base(vec![], unit.clone(), unit)).unwrap()
}

/// Select the unique root of the supplied ascending equation in the open interval (1, 2).
pub(super) fn selected(coefficients: &[i64]) -> SelectedPolynomialField {
    let base = SelectedPolynomialField::from_recursive(native()).unwrap();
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
pub(super) fn check(value: &SelectedPolynomialValue, expected: i64, policy: &Context) {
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
        SelectedPolynomialArithmeticError::Uncertain(UncertaintyReason::StorageUnavailable)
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
        SelectedPolynomialArithmeticError::Uncertain(UncertaintyReason::StorageUnavailable)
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
    assert_eq!(failure, Err(UncertaintyReason::StorageUnavailable));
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

/// Refuse the sum and difference rows before padding a short input. On retry
/// the high coefficients stay in their original field, including zero.
#[test]
fn recursive_row_combine() {
    use hypersolve::recursive_quadratic_field::recursive_quadratic_polynomial_combine;
    let field = native();
    let unit = field.constant(1.into()).unwrap();
    let mut row = vec![unit.clone(); 11];
    row[10] = field.constant(0.into()).unwrap();
    for subtract in [false, true] {
        let combine =
            || recursive_quadratic_polynomial_combine(std::slice::from_ref(&unit), &row, subtract);
        assert!(
            refuse_row::<RecursiveQuadraticValue, _>(row.len(), combine)
                .is_err_and(|reason| reason == UncertaintyReason::StorageUnavailable)
        );
        let result = combine().unwrap();
        assert_eq!(result.len(), row.len());
        let sign = if subtract { -1 } else { 1 };
        for (coefficient, expected) in result
            .iter()
            .zip([1 + sign].into_iter().chain([sign; 9]).chain([0]))
        {
            assert!(coefficient.field().same_field(&field));
            assert_eq!(
                coefficient.exact_real_value_with_retained_witnesses(),
                Some(expected.into())
            );
        }
    }
}

/// Reserve the full convolution row. The square of 1+t+…+t⁵ counts
/// ordered pairs of powers, including both terms of each off-diagonal pair.
#[test]
fn recursive_row_product() {
    use hypersolve::recursive_quadratic_field::recursive_quadratic_polynomial_multiply;
    let field = native();
    let input = vec![field.constant(1.into()).unwrap(); 6];
    for (left, right, expected) in [
        (2, 3, &[1, 2, 2, 1][..]),
        (6, 6, &[1, 2, 3, 4, 5, 6, 5, 4, 3, 2, 1]),
    ] {
        let multiply = || recursive_quadratic_polynomial_multiply(&input[..left], &input[..right]);
        assert!(
            refuse_row::<RecursiveQuadraticValue, _>(expected.len(), multiply)
                .is_err_and(|reason| reason == UncertaintyReason::StorageUnavailable)
        );
        let product = multiply().unwrap();
        assert_eq!(product.len(), expected.len());
        for (coefficient, &expected) in product.iter().zip(expected) {
            assert!(coefficient.field().same_field(&field));
            assert_eq!(
                coefficient.exact_real_value_with_retained_witnesses(),
                Some(expected.into())
            );
        }
    }
}

/// A scale by one can share every value but still needs an output row.
#[test]
fn recursive_row_scale() {
    use hypersolve::recursive_quadratic_field::recursive_quadratic_polynomial_scale;
    let field = native();
    let input = vec![field.constant(2.into()).unwrap(); 11];
    let unit = field.constant(1.into()).unwrap();
    for row in [&input[..4], &input[..]] {
        let scale = || recursive_quadratic_polynomial_scale(row, &unit);
        assert!(
            refuse_row::<RecursiveQuadraticValue, _>(row.len(), scale)
                .is_err_and(|reason| reason == UncertaintyReason::StorageUnavailable)
        );
        let scaled = scale().unwrap();
        assert_eq!(scaled.len(), row.len());
        assert!(scaled.iter().zip(row).all(|(a, b)| a.shares_storage(b)));
    }
}

/// For X=1+…+t¹⁰, Y=W=1, pulling back 3x needs three power
/// tables, six singleton rows (three seeds, Y, W and the accumulator)
/// and four long rows (X, two products and the sum).
#[test]
fn recursive_row_substitution() {
    use hypersolve::recursive_quadratic_field::compose_bivariate_homogeneous_polynomial;
    let field = native();
    let x = vec![field.constant(1.into()).unwrap(); 11];
    let unit = &x[..1];
    let p = hypersolve::BivariatePolynomial::new(vec![vec![], vec![Real::from(3)]]);
    let compose = || compose_bivariate_homogeneous_polynomial(&p, &x, unit, unit, 1);
    for skip in 0..3 {
        assert!(
            refuse_matching_row::<Vec<RecursiveQuadraticValue>, _>(2, skip, compose)
                .is_err_and(|reason| reason == UncertaintyReason::StorageUnavailable)
        );
    }
    for skip in 0..6 {
        assert!(
            refuse_matching_row::<RecursiveQuadraticValue, _>(1, skip, compose)
                .is_err_and(|reason| reason == UncertaintyReason::StorageUnavailable)
        );
    }
    for skip in 0..4 {
        assert!(
            refuse_matching_row::<RecursiveQuadraticValue, _>(x.len(), skip, compose)
                .is_err_and(|reason| reason == UncertaintyReason::StorageUnavailable)
        );
    }
    let result = compose().unwrap();
    assert_eq!(result.len(), x.len());
    for coefficient in result {
        assert!(coefficient.field().same_field(&field));
        assert_eq!(
            coefficient.exact_real_value_with_retained_witnesses(),
            Some(3.into())
        );
    }
}

/// Project √2 times a polynomial. Refuse both extension rows and
/// both borrowed base rows. The positive factor drops out on retry.
#[test]
fn recursive_row_projection() {
    use hypersolve::recursive_quadratic_field::recursive_quadratic_polynomial_projection;
    let base = native();
    let extension = base.extension(base.constant(2.into()).unwrap()).unwrap();
    let generator = support::decided(extension.extension_generator()).unwrap();
    let row = vec![generator; 11];
    for skip in 0..4 {
        let result = refuse_matching_row::<RecursiveQuadraticValue, _>(row.len(), skip, || {
            recursive_quadratic_polynomial_projection(&row)
        });
        assert!(result.is_err_and(|reason| reason == UncertaintyReason::StorageUnavailable));
    }
    let (field, projected) = recursive_quadratic_polynomial_projection(&row).unwrap();
    assert!(RecursiveQuadraticField::Base(field).same_field(&base));
    assert_eq!(projected.dimensions(), &[11]);
    assert_eq!(projected.coefficients(), vec![Real::one(); 11]);
}

/// Packing 3 − 2t + t² over a source-free base must poll work even
/// though no radical needs eliminating. Cancel both before descent and
/// during the last coefficient allocation, then reuse the same handles.
#[test]
fn recursive_projection_stops_before_publication() {
    use hypersolve::recursive_quadratic_field::recursive_quadratic_polynomial_projection as project;
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let field = native();
    let row: Vec<_> = ints(&[3, -2, 1])
        .into_iter()
        .map(|c| field.constant(c).unwrap())
        .collect();
    let check = || {
        let (base, p) = project(&row).unwrap();
        assert!(RecursiveQuadraticField::Base(base).same_field(&field));
        assert_eq!(p.dimensions(), &[3]);
        assert_eq!(p.coefficients(), ints(&[3, -2, 1]));
    };
    check();
    assert_eq!(
        refuse_row::<Real, _>(3, || project(&row)).unwrap_err(),
        UncertaintyReason::StorageUnavailable
    );
    for late in [false, true] {
        let token = CancellationToken::new();
        let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            if late {
                WATCH.set(Some(Layout::array::<Real>(3).unwrap()));
                CANCEL_ON_WATCH.set(Some(token.clone()));
            } else {
                token.cancel();
            }
            let result = project(&row);
            assert!(WATCH.take().is_none());
            assert!(CANCEL_ON_WATCH.take().is_none());
            assert_eq!(result.unwrap_err(), UncertaintyReason::BudgetExhausted);
            assert_eq!(
                row[0].scale(&Real::one()).unwrap_err(),
                UncertaintyReason::BudgetExhausted
            );
            assert_eq!(
                field.lift(&row[0]).unwrap_err(),
                UncertaintyReason::BudgetExhausted
            );
        });
        assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
        check();
    }
}

/// The mixed extension row t − √2 descends to t² − 2. Refuse
/// the two convolution rows and the scaled and subtracted rows
/// individually. A retry keeps both conjugates for sheet replay.
#[test]
fn recursive_mixed_norm_rows() {
    use hypersolve::recursive_quadratic_field::recursive_quadratic_polynomial_projection as project;
    let base = native();
    let field = base.extension(base.constant(2.into()).unwrap()).unwrap();
    let g = support::decided(field.extension_generator()).unwrap();
    let row = [
        g.scale(&Real::from(-1)).unwrap(),
        field.constant(Real::one()).unwrap(),
    ];
    for skip in 0..4 {
        assert_eq!(
            refuse_matching_row::<RecursiveQuadraticValue, _>(3, skip, || project(&row))
                .unwrap_err(),
            UncertaintyReason::StorageUnavailable
        );
    }
    let (owner, norm) = project(&row).unwrap();
    assert!(RecursiveQuadraticField::Base(owner).same_field(&base));
    assert_eq!(norm.dimensions(), &[3]);
    assert_eq!(norm.coefficients(), ints(&[-2, 0, 1]));
}

/// The conjugates of 1 + √2 + √3 satisfy ((t−1)² − 5)² = 24.
/// Check each prefix of the tower and sign the constant coefficient in
/// its original field. Neither policy needs an approximate terminal.
#[cfg(feature = "dispatch-trace")]
#[test]
fn recursive_projection_retains_sign_dispatch() {
    use hyperreal::dispatch_trace;
    use hypersolve::recursive_quadratic_field::recursive_quadratic_polynomial_projection;
    for mode in [support::Mode::Strict, support::Mode::Approximate] {
        for (depth, expected, products, zeros, nonzeros) in [
            (0, &[-1, 1][..], 0, 6, 4),
            (1, &[-1, -2, 1][..], 5, 9, 7),
            (2, &[-8, 16, -4, -4, 1][..], 21, 19, 10),
        ] {
            let policy = Context::new(mode, support::Authority::Defer, false);
            let base = native();
            let mut field = base.clone();
            let mut sum = field.constant(Real::one()).unwrap();
            for &radicand in &[2, 3][..depth] {
                field = field
                    .extension(field.constant(radicand.into()).unwrap())
                    .unwrap();
                let root = support::decided(field.extension_generator()).unwrap();
                sum = field.lift(&sum).unwrap().add(&root).unwrap();
            }
            let row = [
                sum.scale(&Real::from(-1)).unwrap(),
                field.constant(Real::one()).unwrap(),
            ];
            dispatch_trace::reset();
            let ((owner, norm), sign) = dispatch_trace::with_recording(|| {
                (
                    recursive_quadratic_polynomial_projection(&row).unwrap(),
                    support::decided(row[0].sign(&policy).unwrap()),
                )
            });
            let trace = dispatch_trace::take_trace();
            assert!(RecursiveQuadraticField::Base(owner).same_field(&base));
            assert_eq!(norm.dimensions(), &[expected.len()]);
            assert_eq!(norm.coefficients(), ints(expected));
            assert_eq!(sign, RealSign::Negative);
            assert_eq!(policy.policy.observed.get(), 0);
            assert_eq!(trace.path_count("real", "mul", "exact-rational"), products);
            assert_eq!(trace.path_count("real", "zero_status", "zero-scale"), zeros);
            assert_eq!(
                trace.path_count("real", "zero_status", "symbolic-nonzero-scale"),
                nonzeros
            );
            assert_eq!(
                trace.path_count(
                    "hyperlimit",
                    "resolve_real_sign_direct",
                    "structural-real-facts"
                ),
                2
            );
        }
    }
}

/// Only an incompatible generator may decline an image. A refused
/// coefficient copy or a stopped scope must survive a foreign-base map.
#[test]
fn recursive_embedding_preserves_refusals() {
    use hypersolve::recursive_quadratic_field::optional_recursive_image;
    use hypersolve::work_budget::{CancellationToken, WorkBudget, with_cancellable_budget};
    let source = native();
    let target = native();
    let source = source
        .extension(source.constant(2.into()).unwrap())
        .unwrap();
    let target = target
        .extension(target.constant(2.into()).unwrap())
        .unwrap();
    let root = support::decided(source.extension_generator()).unwrap();
    let map = || source.extension_embeddings_to_equivalent_tower(&target);
    let (_, pairs) = map().unwrap();
    assert!(matches!(
        optional_recursive_image(target.embed_value(&root, &[])),
        Classification::Decided(None)
    ));
    let transport = || target.embed_value(&root, &pairs);
    let refusal = refuse_row::<Real, _>(1, transport);
    assert!(matches!(
        optional_recursive_image(refusal),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    ));
    let token = CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        token.cancel();
        assert!(matches!(map(), Err(UncertaintyReason::BudgetExhausted)));
        assert_eq!(transport().unwrap_err(), UncertaintyReason::BudgetExhausted);
    });
    assert!(stopped.result.is_err());
    let mapped = transport().unwrap();
    assert!(mapped.field().same_field(&target));
    let policy = Context::strict();
    assert_eq!(
        support::decided(mapped.sign(&policy).unwrap()),
        RealSign::Positive
    );
    let residual = mapped
        .square()
        .unwrap()
        .subtract(&target.constant(2.into()).unwrap())
        .unwrap();
    assert_eq!(
        support::decided(residual.sign(&policy).unwrap()),
        RealSign::Zero
    );
}

/// Replay 3/(−2) through a native denominator reference. Refuse
/// the last singleton coefficient row of each sign reversal. On
/// retry the selected value must still solve 2x + 3 = 0.
#[test]
fn recursive_replay_negative_denominator_storage() {
    use hypersolve::selected_polynomial_field::SelectedPolynomialDefinitionNode as Node;
    let field = SelectedPolynomialField::from_recursive(native()).unwrap();
    let values = [
        field.constant((-2).into()).unwrap(),
        field.constant(3.into()).unwrap(),
    ];
    let mut graph = SelectedPolynomialDefinition::from_values(&values, 100).unwrap();
    let Node::NativeValue {
        numerator: minus_two,
        ..
    } = graph.nodes[graph.roots[0]]
    else {
        panic!("native negative integer")
    };
    let Node::NativeValue { denominator, .. } = &mut graph.nodes[graph.roots[1]] else {
        panic!("native quotient")
    };
    *denominator = minus_two;
    for mode in [support::Mode::Strict, support::Mode::Approximate] {
        let policy = Context::new(mode, support::Authority::Defer, false);
        let replay = || graph.replay(100, &policy);
        for later in [0, 4] {
            let refusal = refuse_row_from_end::<Real, _>(1, later, replay);
            assert!(matches!(
                refusal.unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
        }
        let values = support::decided(replay().unwrap());
        assert_eq!(values.len(), 2);
        check(&values[0], -2, &policy);
        check(&values[1].scale(&2.into()).unwrap(), -3, &policy);
        assert_eq!(policy.policy.observed.get(), 0);
    }
}
