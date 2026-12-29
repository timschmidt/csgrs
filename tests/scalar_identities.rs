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
