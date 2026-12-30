//! Stop fixed-rank elimination while collecting constraints, minors
//! or interpolation rows. Check the direct report inside the same
//! scope so the enclosing cancellation cannot hide a published value.

use super::*;
use hypersolve::curve_resultant::{
    BivariatePolynomial as B, CurveIntersectionResultantConfig as Config,
    QuadrivariatePolynomial as Q, TrivariateConstraintResultantStatus as Norm,
    TrivariateConstraintSubresultantStatus as Minor, TrivariatePolynomial as T,
    TrivariatePolynomialAxis::Third, TrivariatePolynomialSystemSubresultantStatus as Pair,
    interpolate_integer_node_samples,
    resultant_quadrivariate_polynomial_fourth_axis_constraint as norm4,
    resultant_trivariate_polynomial_univariate_constraint as norm3,
    subresultant_quadrivariate_polynomial_fourth_axis_constraint as minor4,
    subresultant_trivariate_polynomial_system as system,
    subresultant_trivariate_polynomial_univariate_constraint as minor3,
};
use hypersolve::work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget};
use num::BigInt;

/// Allow the first matching request and cancel the active scope during
/// allocation. Verify both the inner classification and the outer receipt.
fn cancel_row<E>(length: usize, check: impl FnOnce()) {
    let token = CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        WATCH.set(Some(Layout::array::<E>(length).unwrap()));
        CANCEL_ON_WATCH.set(Some(token.clone()));
        check();
        assert!(WATCH.take().is_none());
        assert!(CANCEL_ON_WATCH.take().is_none());
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
}

/// Put (v−t)² on the last axis, with t on the first axis. Pad the
/// highest v power to expose the original fiber allocation when needed.
fn square(width: usize) -> (T, Q) {
    let mut v2 = ints(&[0, 0, 1]);
    v2.resize(width, Real::zero());
    let p = T::new(vec![vec![v2], vec![ints(&[0, -2])], vec![ints(&[1])]]);
    let w = Q::new(
        p.coefficients
            .iter()
            .cloned()
            .map(|plane| vec![plane])
            .collect(),
    );
    (p, w)
}

/// A zero input still requires an admitted constraint. Reusing the
/// monic constraint at terminal order must also honor work and storage.
#[test]
fn zero_and_terminal_constraints() {
    let c = ints(&[-2, 0, 1, 0, 0, 0, 0]);
    let zero = T::new(vec![vec![ints(&[0])]]);
    let zero4 = Q::new(vec![zero.coefficients.clone()]);
    let (p, w) = square(3);
    let r = || norm3(&zero, &c, Third, Config::default());
    let s = || norm4(&zero4, &c, Config::default());
    let a = || minor3(&p, &c, Third, 2, Config::default());
    let b = || minor4(&w, &c, 2, Config::default());
    let denied = refuse_row::<Real, _>(7, r);
    assert_eq!(denied.status, Norm::StorageUnavailable);
    assert!(denied.resultant.is_none());
    let denied = refuse_row::<Real, _>(7, s);
    assert_eq!(denied.status, Norm::StorageUnavailable);
    assert!(denied.resultant.is_none());
    let denied = refuse_row::<Real, _>(7, a);
    assert_eq!(denied.status, Minor::StorageUnavailable);
    assert!(denied.coefficients.is_empty());
    let denied = refuse_row::<Real, _>(7, b);
    assert_eq!(denied.status, Minor::StorageUnavailable);
    assert!(denied.coefficients.is_empty());
    cancel_row::<Real>(7, || {
        let report = r();
        assert_eq!(report.status, Norm::BudgetExhausted);
        assert!(report.resultant.is_none());
    });
    cancel_row::<Real>(7, || {
        let report = s();
        assert_eq!(report.status, Norm::BudgetExhausted);
        assert!(report.resultant.is_none());
    });
    cancel_row::<Real>(7, || {
        let report = a();
        assert_eq!(report.status, Minor::BudgetExhausted);
        assert!(report.coefficients.is_empty());
    });
    cancel_row::<Real>(7, || {
        let report = b();
        assert_eq!(report.status, Minor::BudgetExhausted);
        assert!(report.coefficients.is_empty());
    });
    let expected = [-2, 0, 1].map(|v| B::new(vec![ints(&[v])]));
    assert_eq!(r().resultant.unwrap(), expected[1]);
    assert_eq!(s().resultant.unwrap(), zero);
    assert_eq!(a().coefficients, expected);
    assert_eq!(
        b().coefficients,
        expected.map(|p| T::new(vec![p.coefficients]))
    );
}

/// Terminal order takes the second operand on a tie. Reject the
/// three-coefficient table itself, then recover v²−2 in full.
#[test]
fn terminal_system_table() {
    let (p, _) = square(3);
    let q = T::new(vec![vec![ints(&[-2, 0, 1])]]);
    let run = || system(&p, &q, Third, 2, Config::default());
    let denied = refuse_row::<Vec<Real>, _>(3, run);
    assert_eq!(denied.status, Pair::StorageUnavailable);
    assert!(denied.coefficients.is_empty());
    cancel_row::<Vec<Real>>(3, || {
        let report = run();
        assert_eq!(report.status, Pair::BudgetExhausted);
        assert!(report.coefficients.is_empty());
    });
    assert_eq!(
        run().coefficients,
        [-2, 0, 1].map(|v| B::new(vec![ints(&[v])]))
    );
}

/// Keep the nominal degree two while refusing the original seven-slot
/// fiber row. The norm and minor must both discard the whole grid.
#[test]
fn padded_fiber_storage() {
    let (p, w) = square(7);
    let c = ints(&[-2, 0, 1]);
    let q = T::new(vec![vec![c.clone()]]);
    let r = refuse_row::<Real, _>(7, || norm3(&p, &c, Third, Config::default()));
    let s = refuse_row::<Real, _>(7, || norm4(&w, &c, Config::default()));
    let a = refuse_row::<Real, _>(7, || minor3(&p, &c, Third, 1, Config::default()));
    let b = refuse_row::<Real, _>(7, || minor4(&w, &c, 1, Config::default()));
    let pair = refuse_row::<Real, _>(7, || system(&p, &q, Third, 1, Config::default()));
    assert_eq!(r.status, Norm::StorageUnavailable);
    assert_eq!(s.status, Norm::StorageUnavailable);
    assert!(r.resultant.is_none() && s.resultant.is_none());
    assert_eq!(a.status, Minor::StorageUnavailable);
    assert_eq!(b.status, Minor::StorageUnavailable);
    assert_eq!(pair.status, Pair::StorageUnavailable);
    assert!(a.coefficients.is_empty() && b.coefficients.is_empty() && pair.coefficients.is_empty());
    check_square(&p, &w, &q, &c);
}

/// Interrupt the five-node reconstruction or the three-node minor
/// computation, including a stop inside a nested determinant.
#[test]
fn cancelled_norms_and_minors() {
    let (p, w) = square(3);
    let c = ints(&[-2, 0, 1]);
    let q = T::new(vec![vec![c.clone()]]);
    cancel_row::<BigInt>(5, || {
        let r = norm3(&p, &c, Third, Config::default());
        assert_eq!(r.status, Norm::BudgetExhausted);
        assert!(r.resultant.is_none());
    });
    cancel_row::<BigInt>(5, || {
        let r = norm4(&w, &c, Config::default());
        assert_eq!(r.status, Norm::BudgetExhausted);
        assert!(r.resultant.is_none());
    });
    cancel_row::<BigInt>(3, || {
        let r = minor3(&p, &c, Third, 1, Config::default());
        assert_eq!(r.status, Minor::BudgetExhausted);
        assert!(r.coefficients.is_empty());
    });
    cancel_row::<BigInt>(3, || {
        let r = minor4(&w, &c, 1, Config::default());
        assert_eq!(r.status, Minor::BudgetExhausted);
        assert!(r.coefficients.is_empty());
    });
    for (order, length) in [(0, 5), (1, 3)] {
        cancel_row::<BigInt>(length, || {
            let r = system(&p, &q, Third, order, Config::default());
            assert_eq!(r.status, Pair::BudgetExhausted);
            assert!(r.coefficients.is_empty());
        });
    }
    check_square(&p, &w, &q, &c);
}

/// Against v²−2, the norm is (t²−2)² and the first minor is
/// 2tv−t²−2. Preserve both signs, all missing powers and axis order.
fn check_square(p: &T, w: &Q, q: &T, c: &[Real]) {
    let norm = B::new(vec![ints(&[4]), vec![], ints(&[-4]), vec![], ints(&[1])]);
    let minor = [
        B::new(vec![ints(&[-2]), vec![], ints(&[-1])]),
        B::new(vec![vec![], ints(&[2])]),
    ];
    let embed = |p: &B| {
        T::new(
            p.coefficients
                .iter()
                .map(|row| {
                    if row.is_empty() {
                        vec![]
                    } else {
                        vec![row.clone()]
                    }
                })
                .collect(),
        )
    };
    let cfg = Config::default();
    assert_eq!(norm3(p, c, Third, cfg).resultant.unwrap(), norm);
    assert_eq!(norm4(w, c, cfg).resultant.unwrap(), embed(&norm));
    assert_eq!(system(p, q, Third, 0, cfg).coefficients, [norm]);
    assert_eq!(system(p, q, Third, 1, cfg).coefficients, minor);
    assert_eq!(minor3(p, c, Third, 1, cfg).coefficients, minor);
    assert_eq!(
        minor4(w, c, 1, cfg).coefficients,
        minor.each_ref().map(embed)
    );
}

/// Stop inside scalar Newton interpolation. A retry must preserve
/// the exact padded power row, including every trailing zero.
#[test]
fn cancelled_integer_nodes() {
    let values = ints(&[1, 2, 5, 10, 17, 26, 37]);
    cancel_row::<BigInt>(7, || {
        assert_eq!(
            interpolate_integer_node_samples(&values),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    assert_eq!(
        interpolate_integer_node_samples(&values),
        Classification::Decided(ints(&[1, 0, 1, 0, 0, 0, 0]))
    );
}
