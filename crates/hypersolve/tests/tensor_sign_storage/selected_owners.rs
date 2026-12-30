//! Refuse shared selected fields and coordinates after the native proof,
//! including the last replacement in a normalized tuple. Verify recovery
//! through the original selectors, repeated references and defining equations.

use super::definitions::check_cube_root;
use super::field_owners::{cancel, measure};
use super::selected_rows::{check, native, selected};
use super::*;
use hypersolve::ordered_field_roots::OrderedFieldPolynomialContext;
use hypersolve::selected_polynomial_field::{
    SelectedPolynomialArithmeticError as Arithmetic, SelectedPolynomialContext,
    SelectedPolynomialDefinition as Graph, SelectedPolynomialError as Error,
    SelectedPolynomialField as Field,
};

/// Measure the last allocation of a scalar import. Both kinds of
/// projective coordinates share this private value layout.
fn value_layout(field: &Field) -> Layout {
    OBSERVED_NODE.set(Some(Layout::new::<()>()));
    let value = field.constant(2.into()).unwrap();
    let layout = OBSERVED_NODE.take().unwrap();
    check(&value, 2, &Context::strict());
    layout
}

/// Import is a single allocation over an existing native authority.
/// Both failures must be retryable without changing that identity.
#[test]
fn native_import() {
    let base = native();
    let import = || Field::from_recursive(base.clone());
    let (original, layout) = measure(|| import().unwrap());
    assert_eq!(
        refuse_layout(layout, 0, import).unwrap_err(),
        Arithmetic::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    cancel(layout, || match import().unwrap_err() {
        Arithmetic::Uncertain(reason) => reason,
        err => panic!("unexpected field error {err:?}"),
    });
    let field = import().unwrap();
    assert!(original.shares_authority(&field));
    let layout = value_layout(&field);
    let two = || field.constant(2.into());
    assert_eq!(
        refuse_layout_from_end(layout, 0, two).unwrap_err(),
        Arithmetic::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    check(&two().unwrap(), 2, &Context::strict());
}

/// Reject each owner after strict singleton counting and coordinate
/// reduction. Both retries must retain the exact positive cubic root.
#[test]
fn cubic_and_generator() {
    for mode in [support::Mode::Strict, support::Mode::Approximate] {
        let policy = Context::new(mode, support::Authority::Defer, false);
        let native = native();
        let (base, field_layout) = measure(|| Field::from_recursive(native.clone()).unwrap());
        let value_layout = value_layout(&base);
        let row: Vec<_> = ints(&[-2, 0, 0, 1])
            .into_iter()
            .map(|n| base.constant(n).unwrap())
            .collect();
        let select = || {
            base.select(row.clone(), 1.into(), 2.into(), &policy)
                .unwrap()
        };
        assert_eq!(
            support::uncertain(refuse_layout_from_end(field_layout, 0, select)),
            UncertaintyReason::StorageUnavailable
        );
        let child = support::decided(select());
        assert_eq!(child.defining_polynomial().unwrap().len(), 4);
        let generator = || child.generator();
        assert_eq!(
            refuse_layout_from_end(value_layout, 0, generator).unwrap_err(),
            Arithmetic::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        check_cube_root(&generator().unwrap(), &policy);
        assert_eq!(policy.policy.observed.get(), 0);
    }
}

/// Deny each of two rebuilt owners in both native and extension rows.
/// Export the inputs and failed outputs together. Repeated indices prove
/// the failed call left each original allocation in place.
#[test]
fn normalization_is_atomic() {
    let child = selected(&[-2, 0, 0, 1]);
    let layout = value_layout(child.parent().unwrap());
    for field in [child.parent().unwrap(), &child] {
        let policy = Context::strict();
        let mut context = SelectedPolynomialContext {
            field: field.clone(),
            policy: &policy,
        };
        let original = [
            field.constant(6.into()).unwrap(),
            field.constant((-12).into()).unwrap(),
        ];
        let mut tuple = original.clone();
        for later in 0..2 {
            let result = refuse_layout_from_end(layout, later, || {
                tuple.clone_from_slice(&original);
                context.normalize_positive_scale(&mut tuple)
            });
            assert!(matches!(
                result,
                Err(Error::Uncertain(UncertaintyReason::StorageUnavailable))
            ));
            let combined = [original.clone(), tuple.clone()].concat();
            let graph = Graph::from_values(&combined, 100).unwrap();
            assert_eq!(graph.roots[..2], graph.roots[2..]);
        }
        context.normalize_positive_scale(&mut tuple).unwrap();
        check(&tuple[0], 1, &policy);
        check(&tuple[1], -2, &policy);
    }
}

/// Two distinct selections of the same root can share a verified
/// generator image. Refuse retaining that correspondence during both
/// join and replay, then prove equality after embedding and reloading.
#[test]
fn join_and_replay() {
    let native = native();
    let (base, layout) = measure(|| Field::from_recursive(native.clone()).unwrap());
    for mode in [support::Mode::Strict, support::Mode::Approximate] {
        let policy = Context::new(mode, support::Authority::Defer, false);
        let select = || {
            let row = ints(&[-2, 0, 0, 1])
                .into_iter()
                .map(|n| base.constant(n).unwrap())
                .collect();
            support::decided(base.select(row, 1.into(), 2.into(), &policy).unwrap())
        };
        let left = select();
        let right = select();
        assert!(!left.shares_authority(&right));
        let join = || left.joined_with(&right, &policy).unwrap();
        assert_eq!(
            support::uncertain(refuse_layout_from_end(layout, 0, join)),
            UncertaintyReason::StorageUnavailable
        );
        let joined = support::decided(join());
        let values =
            [&left, &right].map(|field| joined.embed(&field.generator().unwrap()).unwrap());
        let graph = Graph::from_values(&values, 1000).unwrap();
        let replay = || graph.replay(graph.nodes.len(), &policy).unwrap();
        for denied in [layout, value_layout(&base)] {
            assert_eq!(
                support::uncertain(refuse_layout_from_end(denied, 0, replay)),
                UncertaintyReason::StorageUnavailable
            );
        }
        let restored = support::decided(replay());
        assert_eq!(restored.len(), 2);
        for row in [values.as_slice(), restored.as_slice()] {
            check_cube_root(&row[0], &policy);
            check(&row[0].subtract(&row[1]).unwrap(), 0, &policy);
        }
        assert_eq!(policy.policy.observed.get(), 0);
    }
}

/// Exhaust the scope before borrowing a shared coefficient. A structural
/// zero, a unit product and a retained join must all respect the same
/// denial. A fresh zero budget still permits these uncharged operations.
#[test]
fn exhausted_shortcuts() {
    use hypersolve::recursive_quadratic_field::{
        RecursiveQuadraticOrderedFieldContext, RecursiveQuadraticOrderedFieldError,
    };
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};

    for mode in [support::Mode::Strict, support::Mode::Approximate] {
        let policy = Context::new(mode, support::Authority::Defer, false);
        let mut native = RecursiveQuadraticOrderedFieldContext {
            field: native(),
            policy: Context::strict(),
        };
        let scalar = native.field.constant(0.into()).unwrap();
        let field = Field::from_recursive(native.field.clone()).unwrap();
        let mut context = SelectedPolynomialContext {
            field: field.clone(),
            policy: &policy,
        };
        let zero = field.constant(0.into()).unwrap();
        let one = field.constant(1.into()).unwrap();
        let join = support::decided(field.joined_with(&field, &policy).unwrap());
        let shortcuts = || {
            [
                field.lift(&one),
                zero.add(&one),
                one.multiply(&one),
                join.embed(&one),
            ]
        };
        let stopped = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            for attempt in shortcuts() {
                assert_eq!(
                    attempt.unwrap_err(),
                    Arithmetic::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            }
            assert!(matches!(
                context.copy_coefficient(&one),
                Err(Error::Uncertain(UncertaintyReason::BudgetExhausted))
            ));
            assert!(matches!(
                context.sign_if_separated(&zero),
                Err(Error::Uncertain(UncertaintyReason::BudgetExhausted))
            ));
            assert!(matches!(
                native.copy_coefficient(&scalar),
                Err(RecursiveQuadraticOrderedFieldError::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ));
        });
        assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let retry = with_budget(WorkBudget::ZERO, || {
            assert!(
                native
                    .copy_coefficient(&scalar)
                    .unwrap()
                    .shares_storage(&scalar)
            );
            assert_eq!(
                context.sign_if_separated(&zero).unwrap(),
                Some(std::cmp::Ordering::Equal)
            );
            let mut results = shortcuts().map(Result::unwrap).to_vec();
            results.push(context.copy_coefficient(&one).unwrap());
            results
        });
        for value in retry.result.unwrap() {
            check(&value, 1, &policy);
        }
        assert_eq!(policy.policy.observed.get(), 0);
    }
}
