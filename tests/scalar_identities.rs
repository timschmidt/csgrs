//! Run the first exact identity constructions in an otherwise cold process.

use hyperreal::{Rational, Real, TransientArithmetic};
#[path = "../crates/hypermesh/src/test_allocation.rs"]
mod test_allocation;

/// The first signed units and zero must work even when the allocator
/// would refuse the next request. Check owned and borrowed negation,
/// repeated use and the shared payloads used by exact arithmetic.
#[test]
fn cold_identities_need_no_storage() {
    let (values, refused) = test_allocation::try_refuse(None, 0, || {
        let unit = Real::one();
        let negative = -unit.clone();
        let zero = Real::zero();
        let opposite = -&negative;
        let signed = -Rational::one_ref();
        let back = -&signed;
        (unit, negative, zero, opposite, signed, back)
    });
    assert!(refused.is_none());
    let (unit, negative, zero, opposite, signed, back) = values;
    assert_eq!(unit, Real::from(1));
    assert_eq!(negative, Real::from(-1));
    assert_eq!(zero, Real::from(0));
    assert_eq!(opposite, unit);
    assert_eq!(signed, Rational::new(-1));
    assert_eq!(
        back.storage_identity(),
        Rational::one_ref().storage_identity()
    );
    assert_eq!((-back).storage_identity(), signed.storage_identity());

    // Confirm that this binary really routes reservations through the injector.
    test_allocation::refuse(None, 0, || Vec::<u8>::new().try_reserve_exact(1)).unwrap_err();
}

/// Exercise both signs of every inline integer and reciprocal power of
/// two that fits in one native limb, including the first 1/2 and 3 used
/// by quadratic knot insertion. Compare against separately formed ratios.
#[test]
fn first_inline_pool_publication_needs_no_heap() {
    for sign in [-1_i64, 1] {
        for n in 2..=64 {
            let (value, refusal) =
                test_allocation::try_refuse(None, 0, || Rational::new(n * sign));
            assert!(refusal.is_none());
            assert_eq!(value, Rational::fraction(n * sign, 1).unwrap());
        }
        for shift in 1..usize::BITS.min(64) {
            let x = f64::from_bits((1023 - u64::from(shift)) << 52);
            let (value, refusal) = test_allocation::try_refuse(None, 0, || {
                Rational::try_from(if sign == 1 { x } else { -x })
            });
            assert!(refusal.is_none());
            assert_eq!(
                value.unwrap(),
                Rational::fraction(sign, 1_u64 << shift).unwrap()
            );
        }
    }
}

/// Negate exact CAD coefficients before constructing the other sign.
/// Include both edges of the inline fraction table. A published larger
/// fraction must also be usable without another owner, even transiently.
#[test]
fn signed_fraction_negation_reuses_the_opposite() {
    for (n, d) in [
        (7_i32, 11_i32),
        (-13, 17),
        (3, 8),
        (-19, 20),
        (20, 19),
        (31, 29),
        (-21, 32),
    ] {
        let ratio = |n| (Real::from(n) / Real::from(d)).unwrap();
        let source = ratio(n);
        let published = (d > 20).then(|| ratio(-n));
        let (opposite, refused) = test_allocation::try_refuse(None, 0, || -source.clone());
        assert!(refused.is_none());
        let expected = published.unwrap_or_else(|| ratio(-n));
        assert_eq!(opposite, expected);
        let value = opposite.exact_rational_ref().unwrap();
        assert_eq!(value, &Rational::fraction(i64::from(-n), d as u64).unwrap());
        assert_eq!(
            value.storage_identity(),
            expected.exact_rational_ref().unwrap().storage_identity()
        );
        let original = source.exact_rational_ref().unwrap();
        let (results, refused) = test_allocation::try_refuse(None, 0, || {
            TransientArithmetic::ReuseOnly.run(|| (-original, -value))
        });
        assert!(refused.is_none());
        assert_eq!(results.0.storage_identity(), value.storage_identity());
        assert_eq!(results.1.storage_identity(), original.storage_identity());
    }
}

/// Refusal of an optional boxed pool entry permits a private exact result.
/// A retry can still publish the same value and later calls borrow it.
#[test]
fn refused_fraction_publication_leaves_the_slot_empty() {
    let ratio = || Rational::try_from(23.0 / 32.0).unwrap();
    let private = test_allocation::refuse(None, 0, ratio);
    let published = ratio();
    assert_eq!(private, Rational::fraction(23, 32).unwrap());
    assert_eq!(private, published);
    assert_ne!(private.storage_identity(), published.storage_identity());
    assert_eq!(ratio().storage_identity(), published.storage_identity());
}

/// Neither nesting order may publish −2 during a cancellable computation.
/// A fresh process keeps the signed slot cold until an unrestricted retry.
#[cfg(not(target_family = "wasm"))]
#[test]
fn cancellation_keeps_chord_differences_private() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    /// Separate the cold child from the parent that runs other scalar tests.
    const CHILD: &str = "CSGRS_COLD_CANCELLABLE_DIFFERENCE";
    if std::env::var_os(CHILD).is_none() {
        let child = std::process::Command::new(std::env::current_exe().unwrap())
            .args(["--exact", "cancellation_keeps_chord_differences_private"])
            .env(CHILD, "1")
            .output()
            .unwrap();
        assert!(
            child.status.success()
                && String::from_utf8_lossy(&child.stdout).contains("1 passed"),
            "{child:?}"
        );
        return;
    }

    let one = Rational::one();
    let three = Rational::new(3);
    let delta = || &one - &three;
    let temporary = || TransientArithmetic::InternIntegers.run(delta);
    let token = CancellationToken::new();
    let cancelled = TransientArithmetic::InternIntegers.run(|| {
        with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            let a = delta();
            let b = temporary();
            assert_eq!(a, b);
            assert_ne!(a.storage_identity(), b.storage_identity());
            token.cancel();
            b
        })
    });
    assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
    let fresh = CancellationToken::new();
    let private = with_cancellable_budget(WorkBudget::UNLIMITED, &fresh, temporary)
        .result
        .unwrap();
    let (published, denied) = test_allocation::try_refuse(None, 0, temporary);
    assert!(denied.is_none());
    assert_eq!(published, Rational::new(-2));
    assert_eq!(private, published);
    assert_ne!(private.storage_identity(), published.storage_identity());
    let reused = with_cancellable_budget(WorkBudget::UNLIMITED, &fresh, temporary)
        .result
        .unwrap();
    assert_eq!(published.storage_identity(), reused.storage_identity());
}

/// The folded cubic's control sum, step and chord use inline values.
/// Refuse the very first request regardless of layout so a new scalar
/// owner cannot escape detection when point and rational sizes differ.
#[test]
fn folded_metric_scalars_need_no_heap() {
    let one = Rational::one();
    let two = Rational::new(2);
    let half = Rational::try_from(0.5).unwrap();
    let square = Rational::try_from(2.25).unwrap();
    let (values, refused) = test_allocation::try_refuse(None, 0, || {
        let sum = &one + &two;
        let peak = &half + &one;
        let step = &peak - &one;
        (sum, peak, step, square.extract_square_reduced())
    });
    assert!(refused.is_none());
    let (sum, peak, step, (root, residual)) = values;
    assert_eq!(sum, Rational::new(3));
    assert_eq!(peak, Rational::fraction(3, 2).unwrap());
    assert_eq!(step, half);
    assert_eq!(root, peak);
    assert_eq!(residual, one);
    assert_eq!(root.storage_identity(), peak.storage_identity());
    assert_eq!(step.storage_identity(), half.storage_identity());
}
