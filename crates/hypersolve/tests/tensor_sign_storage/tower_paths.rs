//! Deny generator paths during exact tower replay and reuse the same
//! selected base and positive sheets after each interruption.

use super::*;
use hypersolve::recursive_quadratic_field::{
    RecursiveQuadraticExtension, RecursiveQuadraticField, recursive_embed_foreign_field,
};
use hypersolve::work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget};
use std::sync::Arc;

/// A path retains one shared handle per generator, with no copy of its radicand.
type Handle = Arc<RecursiveQuadraticExtension>;

/// Adjoin the positive roots of 2, 3, 5 and 7 above the real cube root of two.
/// Keep the parent fields to check the entire chain by identity.
fn tower() -> [RecursiveQuadraticField; 5] {
    let unit = support::constant(1, Real::one());
    let mut field = support::decided(RecursiveQuadraticField::base(
        vec![support::cbrt2()],
        unit.clone(),
        unit,
    ))
    .unwrap();
    std::array::from_fn(|index| {
        if index != 0 {
            let n = [2, 3, 5, 7][index - 1];
            field = field
                .extension(field.constant(Real::from(n)).unwrap())
                .unwrap();
        }
        field.clone()
    })
}

/// Reading the base or depth requires no workspace. An ordered path
/// must reserve exactly one row before it can publish any handles.
#[test]
fn paths_keep_each_parent() {
    let levels = tower();
    for (depth, field) in levels.iter().enumerate() {
        SIZE_LIMIT.set(Some(1));
        let base = field.retained_base();
        let count = field.extension_depth();
        SIZE_LIMIT.set(None);
        assert!(Arc::ptr_eq(base, levels[0].retained_base()));
        assert_eq!(count, depth);
        if depth != 0 {
            assert_eq!(
                refuse_row::<Handle, _>(depth, || field.extension_path()).unwrap_err(),
                UncertaintyReason::StorageUnavailable
            );
        }
        let path = field.extension_path().unwrap();
        assert_eq!(path.len(), depth);
        for (index, extension) in path.into_iter().enumerate() {
            assert!(extension.parent().same_field(&levels[index]));
            assert!(RecursiveQuadraticField::Extension(extension).same_field(&levels[index + 1]));
        }
    }
}

/// Refuse each of the source and target paths, including the original
/// four-handle abort. On retry every generator must map to itself.
#[test]
fn equivalent_paths_retry() {
    let levels = tower();
    let field = &levels[4];
    let replay = || field.extension_embeddings_to_equivalent_tower(field);
    for skip in 0..2 {
        assert_eq!(
            refuse_matching_row::<Handle, _>(4, skip, replay).unwrap_err(),
            UncertaintyReason::StorageUnavailable
        );
        let (base, map) = replay().unwrap();
        assert!(Arc::ptr_eq(&base, field.retained_base()));
        assert_eq!(map.len(), 4);
        for (level, pair) in levels.iter().skip(1).zip(map) {
            assert!(Arc::ptr_eq(pair.source(), pair.target()));
            assert!(RecursiveQuadraticField::Extension(pair.source().clone()).same_field(level));
        }
    }
}

/// The right generator is a new handle for the first left square.
/// Refuse both inputs and the separate candidate search. Retry must
/// select the oldest matching level without adding a duplicate root.
#[test]
fn candidate_path_retry() {
    let levels = tower();
    let left = &levels[4];
    let right = levels[0]
        .extension(levels[0].constant(2.into()).unwrap())
        .unwrap();
    for mode in [support::Mode::Strict, support::Mode::Approximate] {
        let policy = Context::new(mode, support::Authority::Defer, false);
        let join = || left.joined_with(&right, &policy).unwrap();
        for (size, skip) in [(4, 0), (1, 0), (4, 1)] {
            assert_eq!(
                support::uncertain(refuse_matching_row::<Handle, _>(size, skip, join)),
                UncertaintyReason::StorageUnavailable
            );
        }
        let (field, map) = support::decided(join()).unwrap();
        assert!(field.same_field(left));
        assert_eq!(map.len(), 1);
        assert!(RecursiveQuadraticField::Extension(map[0].source().clone()).same_field(&right));
        assert!(RecursiveQuadraticField::Extension(map[0].target().clone()).same_field(&levels[1]));
        assert_eq!(policy.policy.observed.get(), 0);
    }
}

/// Rebuilding on another handle for the same selected tuple must
/// propagate a failed source path through each map construction.
#[test]
fn transport_path_retry() {
    let source = &tower()[4];
    let target = &tower()[0];
    let target_base = target.retained_base();
    let equivalent = || source.rebased_to_equivalent_base(target_base.clone());
    assert_eq!(
        refuse_row::<Handle, _>(4, equivalent).unwrap_err(),
        UncertaintyReason::StorageUnavailable
    );
    let (replayed, map) = equivalent().unwrap();
    assert_eq!(map.len(), 4);
    assert!(Arc::ptr_eq(replayed.retained_base(), target_base));
    let mapped = || source.rebase(target_base.clone(), vec![0]);
    assert_eq!(
        support::uncertain(refuse_row::<Handle, _>(4, mapped)),
        UncertaintyReason::StorageUnavailable
    );
    let (rebased, map) = support::decided(mapped()).unwrap();
    assert_eq!(map.extensions().len(), 4);
    assert!(Arc::ptr_eq(rebased.retained_base(), target_base));
    for mode in [support::Mode::Strict, support::Mode::Approximate] {
        let policy = Context::new(mode, support::Authority::Defer, false);
        let foreign =
            || recursive_embed_foreign_field(source, vec![0], target.clone(), &policy).unwrap();
        assert_eq!(
            support::uncertain(refuse_row::<Handle, _>(4, foreign)),
            UncertaintyReason::StorageUnavailable
        );
        let (joined, map) = support::decided(foreign()).unwrap();
        assert!(Arc::ptr_eq(joined.retained_base(), target_base));
        assert_eq!(map.extensions().len(), 4);
        assert_eq!(joined.extension_depth(), 4);
        assert_eq!(policy.policy.observed.get(), 0);
    }
}

/// Cancel at the reservation itself. No path escapes the exhausted
/// scope and the same tower can subsequently yield all four levels.
#[test]
fn cancel_path_publication() {
    let field = &tower()[4];
    let token = CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        WATCH.set(Some(Layout::array::<Handle>(4).unwrap()));
        CANCEL_ON_WATCH.set(Some(token.clone()));
        let path = field.extension_path();
        assert!(WATCH.take().is_none());
        assert!(CANCEL_ON_WATCH.take().is_none());
        assert_eq!(path.unwrap_err(), UncertaintyReason::BudgetExhausted);
        assert_eq!(
            field.extension_path().unwrap_err(),
            UncertaintyReason::BudgetExhausted
        );
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert_eq!(field.extension_path().unwrap().len(), 4);
}
