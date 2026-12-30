//! A native field, generator and coefficient each need a shared owner.
//! Exercise refusals with prebuilt inputs and cancellation during the
//! allocation itself. Check the same inputs again outside the failed scope.

use super::selected_rows::native;
use super::*;
use hypersolve::recursive_quadratic_field::{
    RecursiveQuadraticField as Field, RecursiveQuadraticValue as Value,
};
use hypersolve::work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget};

/// Measure a single allocation without assuming a pointer width, reference
/// count header or payload layout. The ordinal counter excludes extra work.
pub(super) fn measure<T>(build: impl FnOnce() -> T) -> (T, Layout) {
    OBSERVED_NODE.set(Some(Layout::new::<()>()));
    REFUSAL.set(Some((0, usize::MAX)));
    let result = build();
    let layout = OBSERVED_NODE.take().unwrap();
    assert_eq!(REFUSAL.take(), Some((0, usize::MAX - 1)));
    (result, layout)
}

/// Cancel during the only allocation. The new owner must be dropped before
/// a result becomes visible, even when there is no subsequent arithmetic.
pub(super) fn cancel(layout: Layout, build: impl FnOnce() -> UncertaintyReason) {
    let token = CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        WATCH.set(Some(layout));
        CANCEL_ON_WATCH.set(Some(token.clone()));
        let reason = build();
        assert!(WATCH.take().is_none());
        assert!(CANCEL_ON_WATCH.take().is_none());
        assert_eq!(reason, UncertaintyReason::BudgetExhausted);
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
}

/// The empty source tuple needs neither witness rows nor reductions.
/// Withholding its sole allocation must not look like invalid evidence.
#[test]
fn base_owner() {
    let first = support::tensor(&[], vec![Real::one()]);
    let second = first.clone();
    let (_, layout) = measure(|| support::decided(Field::base(Vec::new(), first, second)).unwrap());
    for interrupted in [false, true] {
        let first = support::tensor(&[], vec![Real::one()]);
        let second = first.clone();
        let build = || support::uncertain(Field::base(Vec::new(), first, second));
        if interrupted {
            cancel(layout, build);
        } else {
            assert_eq!(
                refuse_layout(layout, 0, build),
                UncertaintyReason::StorageUnavailable
            );
        }
    }
    assert!(
        native()
            .constant(Real::zero())
            .unwrap()
            .is_structurally_zero()
    );
}

/// Refuse the generator and its two-coordinate value separately. Retry
/// the positive square root and prove its defining equation in both modes.
#[test]
fn extension_and_element_owners() {
    for mode in [support::Mode::Strict, support::Mode::Approximate] {
        let policy = Context::new(mode, support::Authority::Defer, false);
        let base = native();
        let square = base.constant(2.into()).unwrap();
        let extend = || base.extension(square.clone());
        let (_, layout) = measure(|| extend().unwrap());
        assert_eq!(
            refuse_layout(layout, 0, extend).unwrap_err(),
            UncertaintyReason::StorageUnavailable
        );
        cancel(layout, || extend().unwrap_err());
        let child = extend().unwrap();
        let zero = base.constant(0.into()).unwrap();
        let one = base.constant(1.into()).unwrap();
        let root = || child.element(zero.clone(), one.clone());
        let (_, layout) = measure(|| root().unwrap());
        assert_eq!(
            refuse_layout(layout, 0, root).unwrap_err(),
            UncertaintyReason::StorageUnavailable
        );
        cancel(layout, || root().unwrap_err());
        let root = root().unwrap();
        assert_eq!(
            support::decided(root.sign(&policy).unwrap()),
            RealSign::Positive
        );
        assert!(
            root.square()
                .unwrap()
                .subtract(&child.lift(&square).unwrap())
                .unwrap()
                .is_structurally_zero()
        );
        assert_eq!(policy.policy.observed.get(), 0);
    }
}

/// Rebuilding a tuple with two distinct coefficients needs two new
/// owners. Neither refusal may split an alias or expose a partial scale.
#[test]
fn normalization_owners() {
    let field = native();
    let a = field.constant(6.into()).unwrap();
    let b = field.constant((-12).into()).unwrap();
    let child = field.extension(a.clone()).unwrap();
    let (_, layout) = measure(|| child.element(a.clone(), b.clone()).unwrap());
    assert_eq!(
        refuse_layout(layout, 0, || field.constant(6.into())).unwrap_err(),
        UncertaintyReason::StorageUnavailable
    );
    let original = [&a, &b, &a];
    let mut values = original.map(Clone::clone);
    for skip in 0..2 {
        let failure = refuse_layout(layout, skip, || {
            Value::normalize_positive_scale(&mut values)
        });
        assert_eq!(failure, Err(UncertaintyReason::StorageUnavailable));
        assert!(
            values
                .iter()
                .zip(original)
                .all(|(value, old)| value.shares_storage(old))
        );
    }
    Value::normalize_positive_scale(&mut values).unwrap();
    assert!(values[0].shares_storage(&values[2]));
    assert!(values[0].is_stored_equivalent_to(&field.constant(1.into()).unwrap()));
    assert!(values[1].is_stored_equivalent_to(&field.constant((-2).into()).unwrap()));
}

/// Joining a base with its child must adjoin exactly one new generator.
/// Deny that owner in both join and replay on an equivalent base. Then
/// refuse each coefficient owner in a lift and generator construction.
#[test]
fn transport_owners() {
    let base = native();
    let other = native();
    let two = base.constant(2.into()).unwrap();
    let (child, extension) = measure(|| base.extension(two.clone()).unwrap());
    let (_, value) = measure(|| child.element(two.clone(), two.clone()).unwrap());
    let rebase = || child.rebased_to_equivalent_base(other.retained_base().clone());
    for layout in [value, extension] {
        assert_eq!(
            refuse_layout(layout, 0, rebase).unwrap_err(),
            UncertaintyReason::StorageUnavailable
        );
    }
    let (rebased, map) = rebase().unwrap();
    assert_eq!(map.len(), 1);
    assert!(triomphe::Arc::ptr_eq(
        rebased.retained_base(),
        other.retained_base()
    ));
    for mode in [support::Mode::Strict, support::Mode::Approximate] {
        let policy = Context::new(mode, support::Authority::Defer, false);
        let join = || base.joined_with(&child, &policy).unwrap();
        assert_eq!(
            support::uncertain(refuse_layout(extension, 0, join)),
            UncertaintyReason::StorageUnavailable
        );
        let (joined, map) = support::decided(join()).unwrap();
        assert_eq!(map.len(), 1);
        assert_eq!(joined.extension_depth(), 1);
        for skip in 0..2 {
            assert_eq!(
                refuse_layout(value, skip, || joined.lift(&two)).unwrap_err(),
                UncertaintyReason::StorageUnavailable
            );
        }
        for skip in 0..3 {
            assert_eq!(
                support::uncertain(refuse_layout(value, skip, || joined.extension_generator())),
                UncertaintyReason::StorageUnavailable
            );
        }
        let root = support::decided(joined.extension_generator()).unwrap();
        let expected = joined.lift(&two).unwrap();
        assert!(
            root.square()
                .unwrap()
                .subtract(&expected)
                .unwrap()
                .is_structurally_zero()
        );
        assert_eq!(
            support::decided(root.sign(&policy).unwrap()),
            RealSign::Positive
        );
        assert_eq!(policy.policy.observed.get(), 0);
    }
}
