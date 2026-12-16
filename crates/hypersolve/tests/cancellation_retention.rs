//! A fresh process keeps the interned integer's arithmetic slots cold.

use hyperreal::Rational;
use hypersolve::work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget};

/// The request arrives after exact negation. Keep the result alive to
/// check allocation reuse separately from mathematical equality. A normal
/// retry must still be able to install and recover its own exact result.
#[test]
fn cancellation_leaves_no_negation_on_a_shared_operand() {
    let owner = Rational::new(61);
    let token = CancellationToken::new();
    let mut observed = None;
    let attempt = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        observed = Some(-&owner);
        token.cancel();
    });
    assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
    let transient = observed.unwrap();
    let retry = -&owner;
    assert_eq!(transient, Rational::new(-61));
    assert_eq!(retry, transient);
    assert!(!std::ptr::eq(&*transient, &*retry));
    assert!(std::ptr::eq(&*retry, &*(-&owner)));
}
