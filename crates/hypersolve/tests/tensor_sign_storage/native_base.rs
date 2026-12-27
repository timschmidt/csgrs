//! Native source witnesses must survive interruption and retry on the selected sheet.

use super::*;
use hypersolve::recursive_quadratic_field::RecursiveQuadraticField;
use hypersolve::selected_polynomial_field::{
    SelectedPolynomialDefinition, SelectedPolynomialField,
};
use hypersolve::work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget};

/// Refuse the eleven witness slots after preparing the source tuple. Every
/// cubic must survive retry with its isolator and no invented scalar shortcut.
#[test]
fn refuse_native_table() {
    let roots = vec![support::cbrt2(); 11];
    let original = roots.clone();
    let unit = support::constant(11, Real::one());
    let other = unit.clone();
    let result =
        refuse_row::<Option<Real>, _>(11, || RecursiveQuadraticField::base(roots, unit, other));
    assert_eq!(
        support::uncertain(result),
        UncertaintyReason::StorageUnavailable
    );
    let retry = support::constant(11, Real::one());
    let field = support::decided(RecursiveQuadraticField::base(
        original.clone(),
        retry.clone(),
        retry,
    ))
    .unwrap();
    let base = field.base_and_extension_path().0;
    assert_eq!(base.sources(), original);
    assert_eq!(base.source_real_witnesses(), vec![None; 11]);
}

/// Refusing the final three coefficients cannot turn a provable quadratic
/// witness into a successful field without one. Check both sheet and equation.
#[test]
fn refuse_native_equation() {
    let roots = vec![sqrt2()];
    let unit = support::constant(1, Real::one());
    let base = || RecursiveQuadraticField::base(roots.clone(), unit.clone(), unit.clone());
    let result = refuse_final_row::<Real, _>(3, base);
    assert_eq!(
        support::uncertain(result),
        UncertaintyReason::StorageUnavailable
    );
    let retry = support::decided(base())
        .unwrap()
        .base_and_extension_path()
        .0;
    assert_eq!(retry.sources(), roots);
    let point = retry.source_real_witnesses()[0].as_ref().unwrap();
    assert_eq!(support::certified_sign(point), RealSign::Positive);
    assert_eq!(
        support::certified_sign(&(point * point - Real::from(2))),
        RealSign::Zero
    );
}

/// A stale point or wrong rank declines admission. Cancellation before
/// importing a valid point reports stopped work even with no compaction.
#[test]
fn invalid_tuple_and_cancelled_point() {
    let root = support::exact(&Real::from(7));
    let unit = support::constant(1, Real::one());
    let base = |source| RecursiveQuadraticField::base(vec![source], unit.clone(), unit.clone());
    let mut stale = root.clone();
    stale.polynomial_coefficients[0] = Real::one();
    assert!(support::decided(base(stale)).is_none());
    assert!(
        support::decided(RecursiveQuadraticField::base(
            vec![root.clone()],
            unit.clone(),
            support::tensor(&[], vec![Real::one()])
        ))
        .is_none()
    );
    let token = CancellationToken::new();
    token.cancel();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        assert_eq!(
            support::uncertain(base(root.clone())),
            UncertaintyReason::BudgetExhausted
        );
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    let retry = support::decided(base(root))
        .unwrap()
        .base_and_extension_path()
        .0;
    assert_eq!(retry.source_real_witnesses(), &[Some(Real::from(7))]);
}

/// Build a native constant field on distinct explicit roots so that a
/// witness row has a different size from every coefficient row.
fn explicit_axes(range: std::ops::Range<i32>) -> SelectedPolynomialField {
    let unit = support::constant(range.len(), Real::one());
    let sources = range.map(|n| support::exact(&Real::from(n))).collect();
    SelectedPolynomialField::from_recursive(
        support::decided(RecursiveQuadraticField::base(sources, unit.clone(), unit)).unwrap(),
    )
}

/// Refuse the validation and publication tables separately. Replay the same
/// records at their exact limit and check the original value in the new field.
#[test]
fn native_replay_witness_tables() {
    let value = explicit_axes(1..12).constant(3.into()).unwrap();
    let graph = SelectedPolynomialDefinition::from_values(&[value], 100).unwrap();
    for mode in [support::Mode::Strict, support::Mode::Approximate] {
        let policy = Context::new(mode, support::Authority::Defer, false);
        let replay = || graph.replay(graph.nodes.len(), &policy).unwrap();
        for skip in [0, 1] {
            let refused = refuse_matching_row::<Option<Real>, _>(11, skip, replay);
            assert_eq!(
                support::uncertain(refused),
                UncertaintyReason::StorageUnavailable
            );
            let values = support::decided(replay());
            assert_eq!(values.len(), 1);
            let three = values[0].field().constant(3.into()).unwrap();
            let residual = values[0].subtract(&three).unwrap();
            assert_eq!(
                support::decided(residual.sign(&policy).unwrap()),
                RealSign::Zero
            );
            assert_eq!(policy.policy.observed.get(), 0);
        }
    }
}

/// The merged tuple needs eleven witnesses. Reuse both input fields
/// after refusal and verify their constants in the shared field.
#[test]
fn native_join_witness_table() {
    let left = explicit_axes(1..6);
    let right = explicit_axes(6..12);
    for mode in [support::Mode::Strict, support::Mode::Approximate] {
        let policy = Context::new(mode, support::Authority::Defer, false);
        let join = || left.joined_with(&right, &policy).unwrap();
        assert_eq!(
            support::uncertain(refuse_row::<Option<Real>, _>(11, join)),
            UncertaintyReason::StorageUnavailable
        );
        let joined = support::decided(join());
        let a = joined.embed(&left.constant(3.into()).unwrap()).unwrap();
        let b = joined.embed(&right.constant(2.into()).unwrap()).unwrap();
        assert!(a.field().shares_authority(b.field()));
        assert_eq!(
            support::decided(a.subtract(&b).unwrap().sign(&policy).unwrap()),
            RealSign::Positive
        );
        assert_eq!(policy.policy.observed.get(), 0);
    }
}
