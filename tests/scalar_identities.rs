//! Run the first exact identity constructions in an otherwise cold process.

use hyperreal::{Rational, Real};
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
            Rational::with_transient_arithmetic(|| (-original, -value))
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
