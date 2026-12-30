//! Exact cache-reuse and source-lifetime regression witnesses.
//!
//! Non-interned sources make weak-lifetime assertions independent of static
//! pools. Tests combine arithmetic answers, pointer reuse and weak expiration;
//! these finite schedules do not prove every possible concurrent interleaving.
use super::*;
use std::sync::{Arc, Barrier};

/// Build an independent BigRational value from canonical public parts.
///
/// The accessors may canonicalize an internal unreduced value. BigRational then
/// performs reference arithmetic independently of Hyperreal's retention slots.
fn exact_reference(value: &Rational) -> num::BigRational {
    num::BigRational::new(
        BigInt::from_biguint(value.sign(), value.numerator().clone()),
        BigInt::from(value.denominator().clone()),
    )
}

/// Exercise four first-cache layouts with two sums, inverse, negation and a square pair.
///
/// Checks independently specified fractions and 5,000,000,000 = 50,000^2 * 2,
/// then pointer reuse for both sums and unary results. Dropping the source must
/// expire its weak handle while retained outputs still compose to -1 and
/// 1/500,000,000. The square pair is checked by value, not pointer identity.
#[test]
fn initial_cache_kinds_preserve_two_linear_pairs_and_both_unary_results() {
    for first in 0..4 {
        let left = Rational::new(5_000_000_000_i64);
        let first_right = Rational::fraction(11, 1_000_000_000).unwrap();
        let second_right = Rational::fraction(13, 1_000_000_000).unwrap();
        match first {
            0 => {
                let _ = &left + &first_right;
                let _ = &left + &first_right;
            }
            1 => {
                let _ = left.clone().inverse().unwrap();
            }
            2 => {
                let _ = -&left;
            }
            3 => {
                let _ = left.clone().extract_square_reduced_retained();
                let _ = left.clone().extract_square_reduced_retained();
            }
            _ => unreachable!(),
        }
        let inverse = left.clone().inverse().unwrap();
        let negative = -&left;
        let _ = &left + &first_right;
        let a = &left + &first_right;
        let _ = &left + &second_right;
        let b = &left + &second_right;
        let _ = left.clone().extract_square_reduced_retained();
        let square = left.clone().extract_square_reduced_retained();
        assert_eq!(
            a,
            Rational::fraction(5_000_000_000_000_000_011_i64, 1_000_000_000).unwrap()
        );
        assert_eq!(
            b,
            Rational::fraction(5_000_000_000_000_000_013_i64, 1_000_000_000).unwrap()
        );
        assert_eq!(inverse, Rational::fraction(1_i64, 5_000_000_000).unwrap());
        assert_eq!(negative, Rational::new(-5_000_000_000_i64));
        assert_eq!(square, (Rational::new(50_000), Rational::new(2)));
        assert!(Payload::ptr_eq(&a.0, &(&left + &first_right).0));
        assert!(Payload::ptr_eq(&b.0, &(&left + &second_right).0));
        assert!(Payload::ptr_eq(
            &inverse.0,
            &left.clone().inverse().unwrap().0
        ));
        assert!(Payload::ptr_eq(&negative.0, &(-&left).0));
        let owner = Payload::downgrade(&left.0);
        drop(left);
        assert!(owner.upgrade().is_none());
        assert_eq!(&inverse * &negative, Rational::new(-1));
        assert_eq!(&b - &a, Rational::fraction(1, 500_000_000).unwrap());
    }
}

/// Race late reciprocal and negation publication after square/linear cache setup.
///
/// Four barrier-synchronized workers run 32 rounds each in alternating operation
/// orders, checking exact values and the product -1. The parent releases its source
/// before starting them; joining all workers must leave the weak source expired.
/// This is a finite lifetime/value witness, not an exhaustive concurrency proof.
#[test]
fn concurrent_late_unary_publication_preserves_values_and_source_lifetime() {
    let left = Rational::new(5_000_000_000_i64);
    let one = Rational::fraction(11, 1_000_000_000).unwrap();
    let two = Rational::fraction(13, 1_000_000_000).unwrap();
    let _ = left.clone().extract_square_reduced_retained();
    let _ = left.clone().extract_square_reduced_retained();
    let _ = &left + &one;
    let _ = &left + &two;
    let barrier = Arc::new(Barrier::new(5));
    let owner = Payload::downgrade(&left.0);
    let threads = (0..4)
        .map(|worker| {
            let value = left.clone();
            let barrier = barrier.clone();
            std::thread::spawn(move || {
                barrier.wait();
                for _ in 0..32 {
                    let (inverse, negative) = if worker % 2 == 0 {
                        (value.clone().inverse().unwrap(), -&value)
                    } else {
                        let negative = -&value;
                        (value.clone().inverse().unwrap(), negative)
                    };
                    assert_eq!(inverse, Rational::fraction(1_i64, 5_000_000_000).unwrap());
                    assert_eq!(negative, Rational::new(-5_000_000_000_i64));
                    assert_eq!(&inverse * &negative, Rational::new(-1));
                }
            })
        })
        .collect::<Vec<_>>();
    drop(left);
    barrier.wait();
    for worker in threads {
        worker.join().unwrap();
    }
    assert!(owner.upgrade().is_none());
}

/// Compare wide-source cache churn against BigRational and check operand release.
///
/// Uses (2^513+33)/(2^257+73), 24 non-interned operands i/97 and three rounds of
/// sum/difference/product/negation/inverse per operand. Weak operand/source
/// expiration and retained-sum checks show these outputs survive their inputs
/// without requiring the inputs to remain strongly owned.
#[test]
fn wide_values_and_replaced_operands_keep_independent_exact_answers() {
    let numerator = (BigUint::one() << 513_usize) + 33_u8;
    let denominator = (BigUint::one() << 257_usize) + 73_u8;
    let value = Rational::from_parts_raw(Plus, numerator.clone(), denominator.clone());
    let reference = num::BigRational::new(BigInt::from(numerator), BigInt::from(denominator));
    let owner = Payload::downgrade(&value.0);
    let mut retained = Vec::new();
    for index in 1..=24_i64 {
        let other = Rational::fraction(index, 97).unwrap();
        let other_reference = num::BigRational::new(BigInt::from(index), BigInt::from(97));
        let weak_other = Payload::downgrade(&other.0);
        for _ in 0..3 {
            assert_eq!(
                exact_reference(&(&value + &other)),
                &reference + &other_reference
            );
            assert_eq!(
                exact_reference(&(&value - &other)),
                &reference - &other_reference
            );
            assert_eq!(
                exact_reference(&(&value * &other)),
                &reference * &other_reference
            );
            assert_eq!(exact_reference(&(-&value)), -&reference);
            assert_eq!(
                exact_reference(&value.clone().inverse().unwrap()),
                reference.recip()
            );
        }
        retained.push((&value + &other, &reference + other_reference));
        drop(other);
        assert!(weak_other.upgrade().is_none());
    }
    drop(value);
    assert!(owner.upgrade().is_none());
    for (actual, expected) in retained {
        assert_eq!(exact_reference(&actual), expected);
    }
}

/// `numerator · 2^80 / denominator`, wider than a machine word.
fn wide(numerator: i64, denominator: u64) -> Rational {
    &Rational::fraction(numerator, denominator).unwrap()
        * &Rational::from_bigint(BigInt::from(1_u8) << 80_u32)
}

/// Static integer, dyadic and general-fraction owners must release wide results.
///
/// Exhausts the nonpooled operand's eligible slots first so that any surviving
/// result would be retained through the process-lifetime owner. Exact products
/// are checked against BigRational independently of the cache layout.
#[test]
fn interned_constants_do_not_pin_wide_results() {
    // Word-sized arithmetic results come from the interned pools, which live
    // for the whole process (simulation states start out this small).
    let pooled = |make: &dyn Fn() -> Rational| {
        let (a, b) = (make(), make());
        assert!(Payload::ptr_eq(&a.0, &b.0), "{a:?} is not interned");
        a
    };
    let third = Rational::fraction(1, 3).unwrap();
    let constants = [
        pooled(&|| &Rational::fraction(3, 2).unwrap() * &Rational::new(2)),
        pooled(&|| &Rational::fraction(-3, 2).unwrap() * &Rational::new(2)),
        pooled(&|| &Rational::fraction(1, 128).unwrap() * &Rational::new(2)),
        pooled(&|| &Rational::fraction(-5, 21).unwrap() * &(&third * &Rational::new(9))),
        Rational::one(),
        Rational::minus_one(),
    ];
    for constant in &constants {
        let pooled = Payload::downgrade(&constant.0);
        // Wider than a word, so the interned owner may not keep the results.
        let value = wide(5_000_000_011, 1_000_000_007);
        // Fill the value's own write-once slots, so later results can only be
        // retained on the interned partner.
        for partner in 0..3_i64 {
            let partner = wide(17 + partner, 1_000_000_009);
            let _ = &value * &partner;
            let _ = &value + &partner;
            let _ = &value - &partner;
        }
        let product = &value * constant;
        let sum = &value + constant;
        let difference = constant - &value;
        let products = Payload::downgrade(&product.0);
        let sums = Payload::downgrade(&sum.0);
        let differences = Payload::downgrade(&difference.0);
        assert_eq!(
            exact_reference(&product),
            exact_reference(&value) * exact_reference(constant)
        );
        drop((product, sum, difference, value));
        assert!(
            products.upgrade().is_none(),
            "{constant:?} pinned a product"
        );
        assert!(sums.upgrade().is_none(), "{constant:?} pinned a sum");
        assert!(
            differences.upgrade().is_none(),
            "{constant:?} pinned a difference"
        );
        assert!(pooled.upgrade().is_some());
    }
}

/// A small result retained by a pool must inherit protection before further use.
///
/// Multiplies a nonpooled small fraction by pooled three, then checks expiration
/// of wide products and sums formed from that result after their other owners
/// are dropped. This tests one generation beyond the original static owner.
#[test]
fn small_results_kept_by_interned_constants_do_not_pin_wide_descendants() {
    let pooled = &Rational::fraction(3, 2).unwrap() * &Rational::new(2);
    let again = &Rational::fraction(3, 2).unwrap() * &Rational::new(2);
    assert!(Payload::ptr_eq(&pooled.0, &again.0), "3 is interned");
    // A word-sized result that the interned value may keep, and so lives as
    // long as the pool.
    let small = Rational::fraction(1_000_000_007, 1_000_000_009).unwrap();
    for partner in 0..3_i64 {
        let partner = Rational::fraction(1_000_000_011 + partner, 1_000_000_013).unwrap();
        let _ = &small * &partner;
        let _ = &small + &partner;
    }
    let kept = &small * &pooled;
    // Results computed from the kept value must not stay alive through it.
    let value = wide(5_000_000_011, 1_000_000_007);
    for partner in 0..3_i64 {
        let partner = wide(17 + partner, 1_000_000_009);
        let _ = &value * &partner;
        let _ = &value + &partner;
        let _ = &value - &partner;
    }
    let product = &value * &kept;
    let sum = &value + &kept;
    let products = Payload::downgrade(&product.0);
    let sums = Payload::downgrade(&sum.0);
    drop((product, sum, value, small, kept));
    assert!(
        products.upgrade().is_none(),
        "a kept small result pinned a product"
    );
    assert!(sums.upgrade().is_none(), "a kept small result pinned a sum");
}

/// Inspect every strong cache edge reachable from a quiescent protected root.
///
/// Includes strong results in all five linear slots, the primary product
/// and both square factors. Weak operand keys and unary backlinks are excluded.
/// The visited set tolerates sharing and pooled cycles; the caller must join
/// writers first because a concurrent snapshot could miss a later publication.
/// Returns the number of distinct payloads, without claiming a memory bound.
fn assert_protected_graph(root: &Rational) -> usize {
    let mut pending = vec![root.clone()];
    let mut seen = std::collections::HashSet::new();
    while let Some(value) = pending.pop() {
        if !seen.insert(Payload::as_ptr(&value.0)) {
            continue;
        }
        assert!(value.retained_fact(RETAINED_CACHE_PROTECTED));
        assert!(value.numerator.bits() <= 64);
        assert!(value.denominator.bits() <= 64);
        if let Some(product) = value.product_cache.get() {
            pending.push(product.result.clone());
        }
        if let Some(cache) = value.linear_cache.get() {
            for entry in [
                Some(&cache.primary),
                cache.secondary.get(),
                cache.tertiary.get(),
                cache.quaternary.get(),
                cache.quinary.get(),
            ]
            .into_iter()
            .flatten()
            {
                match entry {
                    CachedRationalLinearEntry::Binary { result, .. }
                    | CachedRationalLinearEntry::Inverse(CachedRationalUnary::Strong(result))
                    | CachedRationalLinearEntry::Negation(CachedRationalUnary::Strong(result)) => {
                        pending.push(result.clone());
                    }
                    CachedRationalLinearEntry::Inverse(CachedRationalUnary::Weak(_))
                    | CachedRationalLinearEntry::Negation(CachedRationalUnary::Weak(_))
                    | CachedRationalLinearEntry::SquareReductionPlaceholder => {}
                }
            }
            if let Some(pair) = cache.square_reduction.get() {
                pending.extend([pair.square.clone(), pair.rest.clone()]);
            }
        }
    }
    seen.len()
}

/// Exercise every publishing operation, then consume its promoted result again.
///
/// Fresh local protected owners use the same policy as static pools without
/// inheriting other tests' slot history. Product, sum, difference, reciprocal,
/// negation and both square factors are checked by independent exact arithmetic.
/// Their wide descendants must expire while the protected ancestors remain live;
/// the final graph walk checks every retained strong edge, not only direct slots.
#[test]
fn protected_publication_preserves_transitive_word_limits() {
    for operation in 0..6 {
        let owner =
            Rational::with_protected_cache(Plus, BigUint::from(97_u8), BigUint::from(89_u8));
        let other = Rational::fraction(1_000_000_007, 1_000_000_009).unwrap();
        let a = exact_reference(&owner);
        let b = exact_reference(&other);
        let outputs = match operation {
            0 => vec![(&owner * &other, &a * &b)],
            1 => {
                let _ = &owner + &other;
                vec![(&owner + &other, &a + &b)]
            }
            2 => {
                let _ = &owner - &other;
                vec![(&owner - &other, &a - &b)]
            }
            3 => vec![(owner.clone().inverse().unwrap(), a.recip())],
            4 => vec![(-&owner, -a)],
            5 => {
                let _ = owner.clone().extract_square_reduced_retained();
                let (square, rest) = owner.clone().extract_square_reduced_retained();
                vec![
                    (square, num::BigRational::new(1.into(), 89.into())),
                    (rest, num::BigRational::from_integer(8633.into())),
                ]
            }
            _ => unreachable!(),
        };
        for (result, expected) in outputs {
            assert_eq!(exact_reference(&result), expected);
            assert!(result.retained_fact(RETAINED_CACHE_PROTECTED));
            let large = wide(1, 1);
            let factor = num::BigRational::from_integer(BigInt::one() << 80_usize);
            let descendants = [&result * &large, &result + &large, &result - &large];
            for (actual, expected) in descendants.iter().zip([
                &expected * &factor,
                &expected + &factor,
                &expected - &factor,
            ]) {
                assert_eq!(exact_reference(actual), expected);
            }
            let weak = descendants
                .each_ref()
                .map(|value| Payload::downgrade(&value.0));
            drop((descendants, large));
            assert!(weak.iter().all(|value| value.upgrade().is_none()));
            assert_protected_graph(&result);
        }
        assert!(assert_protected_graph(&owner) > 1);
        let weak = Payload::downgrade(&owner.0);
        drop(owner);
        assert!(weak.upgrade().is_none());
    }
}

/// Race publication and subsequent use through one shared protected owner.
///
/// Four workers each run 32 exact product/sum rounds with distinct small operands,
/// immediately consuming every output in a wide product. Those wide products must
/// expire despite the live root. One operand reduces to one: the uncached add-one
/// shortcut may return an unprotected value, which must release its descendants
/// when dropped. After joining, inspect the whole protected graph and release the
/// local root. This finite schedule does not exhaust interleavings.
#[test]
fn concurrent_protected_publication_does_not_pin_wide_descendants() {
    let owner = Rational::with_protected_cache(Plus, BigUint::from(97_u8), BigUint::from(89_u8));
    let _ = &owner + Rational::new(101);
    let barrier = Arc::new(Barrier::new(5));
    let workers = (0..4)
        .map(|worker| {
            let owner = owner.clone();
            let barrier = barrier.clone();
            std::thread::spawn(move || {
                barrier.wait();
                for round in 0..32 {
                    let other =
                        Rational::fraction(1_000_003 + worker * 32 + round, 1_000_037).unwrap();
                    let a = exact_reference(&owner);
                    let b = exact_reference(&other);
                    for (result, expected) in
                        [(&owner * &other, &a * &b), (&owner + &other, &a + &b)]
                    {
                        assert_eq!(exact_reference(&result), expected);
                        let protected = result.retained_fact(RETAINED_CACHE_PROTECTED);
                        if !protected {
                            assert!(other.is_one());
                            assert_eq!(expected, &a + num::BigRational::one());
                        }
                        let large = wide(1, 1);
                        let product = &result * &large;
                        assert_eq!(
                            exact_reference(&product),
                            expected * num::BigRational::from_integer(BigInt::one() << 80_usize)
                        );
                        let weak = Payload::downgrade(&product.0);
                        drop((product, large));
                        if !protected {
                            drop(result);
                        }
                        assert!(weak.upgrade().is_none());
                    }
                }
            })
        })
        .collect::<Vec<_>>();
    barrier.wait();
    for worker in workers {
        worker.join().unwrap();
    }
    assert!(assert_protected_graph(&owner) > 1);
    let weak = Payload::downgrade(&owner.0);
    drop(owner);
    assert!(weak.upgrade().is_none());
}

/// At the upper end of the packed exponent field, learning the exact dyadic
/// shift must preserve the adjacent cache-protection and relative-filter flags.
/// Beyond it, a second query must still recover the full mathematical exponent.
#[test]
fn dyadic_exponent_boundary_preserves_cache_flags_and_exact_reciprocal() {
    let largest_encoded = (1_u64 << 22) - 2;
    for shift in [largest_encoded, largest_encoded + 1] {
        let denominator = BigUint::one() << shift as usize;
        let value = Rational::from_parts_raw(Plus, BigUint::one(), denominator.clone());
        for _ in 0..2 {
            assert_eq!(value.dyadic_denominator_shift_if_reduced(), Some(shift));
            let bits = value
                .retained_facts
                .load(std::sync::atomic::Ordering::Relaxed);
            assert_eq!(
                bits & (RETAINED_CACHE_PROTECTED | RETAINED_RELATIVE_F64_FILTER_VIEW),
                0
            );
            let packed = (bits & RETAINED_DYADIC_SHIFT_MASK) >> RETAINED_DYADIC_SHIFT_OFFSET;
            assert_eq!(
                u64::from(packed),
                if shift == largest_encoded {
                    shift + 1
                } else {
                    0
                }
            );
            assert_eq!(
                bits & (RETAINED_DYADIC_KNOWN | RETAINED_DYADIC_VALUE),
                RETAINED_DYADIC_KNOWN | RETAINED_DYADIC_VALUE
            );
        }
        let reciprocal = value.inverse().unwrap();
        assert_eq!(reciprocal.numerator(), &denominator);
        assert_eq!(reciprocal.denominator(), &BigUint::one());
    }
    let small = Rational::with_protected_cache(Plus, BigUint::from(3_u8), BigUint::from(8_u8));
    // The exactly representable value also satisfies the relative-filter contract.
    small.retain_fact(RETAINED_RELATIVE_F64_FILTER_VIEW);
    for _ in 0..2 {
        assert_eq!(small.dyadic_denominator_shift(), Some(3));
        assert!(small.retained_fact(RETAINED_CACHE_PROTECTED));
        assert!(small.retained_fact(RETAINED_RELATIVE_F64_FILTER_VIEW));
    }
}

/// A protected cache can retain many successive word-sized values. Grow each
/// magnitude separately to 64 bits and verify that the 65-bit successor expires
/// while the entire accepted chain is still reachable from its first owner.
#[test]
fn protected_small_product_chains_stop_at_the_first_wide_component() {
    for (numerator, denominator) in [(2_u8, 1_u8), (1, 2)] {
        let factor = Rational::with_protected_cache(Plus, numerator.into(), denominator.into());
        let root = Rational::with_protected_cache(Plus, 97_u8.into(), 89_u8.into());
        let mut current = root.clone();
        for shift in 1..=58 {
            let next = &current * &factor;
            let mut expected_num = BigUint::from(97_u8);
            let mut expected_den = BigUint::from(89_u8);
            if numerator == 2 {
                expected_num <<= shift as usize;
            } else {
                expected_den <<= shift as usize;
            }
            assert_eq!(next.numerator(), &expected_num);
            assert_eq!(next.denominator(), &expected_den);
            if shift == 58 {
                let wide = Payload::downgrade(&next.0);
                drop(next);
                assert!(wide.upgrade().is_none());
            } else {
                assert!(next.retained_fact(RETAINED_CACHE_PROTECTED));
                current = next;
            }
        }
        let last_accepted = Payload::downgrade(&current.0);
        drop(current);
        assert!(last_accepted.upgrade().is_some());
        assert_eq!(assert_protected_graph(&root), 58);
        drop(root);
        assert!(last_accepted.upgrade().is_none());
    }
}

/// Exercise the same protected owners as the process pools without depending
/// on test order. Even a one-word result must expire with the transient
/// operation. Both eligible operands remain alive during the lifetime check.
#[test]
fn transient_arithmetic_does_not_pin_cancelled_results() {
    for op in 0..6 {
        let owner = Rational::with_protected_cache(Plus, 97_u8.into(), 89_u8.into());
        let other = Rational::with_protected_cache(Plus, 103_u8.into(), 101_u8.into());
        let a = exact_reference(&owner);
        let b = exact_reference(&other);
        let weak = TransientArithmetic::ReuseOnly.run(|| {
            let outputs = match op {
                0 => vec![(&owner * &other, &a * &b)],
                1 => vec![(&owner + &other, &a + &b)],
                2 => vec![(&owner - &other, &a - &b)],
                3 => vec![(owner.clone().inverse().unwrap(), a.recip())],
                4 => vec![(-&owner, -a)],
                5 => {
                    let (square, rest) = owner.clone().extract_square_reduced_retained();
                    vec![
                        (square, num::BigRational::new(1.into(), 89.into())),
                        (rest, num::BigRational::from_integer(8633.into())),
                    ]
                }
                _ => unreachable!(),
            };
            outputs
                .into_iter()
                .map(|(result, expected)| {
                    assert_eq!(exact_reference(&result), expected);
                    Payload::downgrade(&result.0)
                })
                .collect::<Vec<_>>()
        });
        assert!(
            weak.iter().all(|value| value.upgrade().is_none()),
            "operation {op}"
        );
        for operand in [&owner, &other] {
            assert!(operand.product_cache.get().is_none());
            assert!(operand.linear_cache.get().is_none());
        }
    }
}

/// Warm evidence stays usable. A nested unwind must preserve the outer
/// restriction, and an outer unwind must restore ordinary publication.
#[test]
fn transient_arithmetic_restores_nested_modes() {
    let warm = Rational::with_protected_cache(Plus, 97_u8.into(), 89_u8.into());
    let cold = Rational::with_protected_cache(Plus, 103_u8.into(), 101_u8.into());
    let negative = -&warm;
    let outer = std::panic::catch_unwind(|| {
        TransientArithmetic::ReuseOnly.run(|| {
            let inner = std::panic::catch_unwind(|| {
                TransientArithmetic::ReuseOnly.run(|| panic!("inner cancellation"))
            });
            assert!(inner.is_err());
            assert!(Payload::ptr_eq(&negative.0, &(-&warm).0));
            drop(-&cold);
            panic!("outer cancellation")
        })
    });
    assert_eq!(
        outer.unwrap_err().downcast_ref::<&str>(),
        Some(&"outer cancellation")
    );
    assert!(cold.linear_cache.get().is_none());
    let negative = -&cold;
    assert!(Payload::ptr_eq(&negative.0, &(-&cold).0));
}

/// A private cold slot makes the no-publication check independent of
/// unrelated pool activity. A later ordinary lookup can populate it and
/// subsequent transient lookups can reuse the same allocation.
#[test]
fn transient_arithmetic_keeps_cold_slots_empty() {
    /// Isolated process-lifetime entry, independent of ordinary pool use.
    static SLOT: OnceLock<RationalData> = OnceLock::new();
    let read = || {
        Rational::small_pool_entry(SmallSlot::Inline(&SLOT), || {
            RationalData::protected(Plus, 5_u8.into(), 7_u8.into())
        })
    };
    assert!(TransientArithmetic::ReuseOnly.run(read).is_none());
    assert!(SLOT.get().is_none());
    let normal = read().unwrap();
    let warm = TransientArithmetic::ReuseOnly.run(read).unwrap();
    assert!(Payload::ptr_eq(&warm.0, &normal.0));
}

/// Install a weak relation in the tertiary slot and an independently owned
/// copy in the next slot. After expiry, reciprocal lookup stops at the first
/// matching relation while negation searches for a live one. Both operators
/// must still give the exact answer and leave the primary sum intact.
#[test]
fn expired_unary_links_preserve_operation_specific_lookup_order() {
    for inverse in [false, true] {
        let value = Rational::new(65);
        let other = Rational::new(66);
        let sum = Rational::new(131);
        assert!(Rational::retain_linear(
            &value,
            &other,
            CachedRationalLinearKind::Sum,
            &sum
        ));
        let make_target = || {
            if inverse {
                Rational::from_parts_raw(Plus, BigUint::one(), 65_u8.into())
            } else {
                Rational::new(-65)
            }
        };
        let install = |link| {
            if inverse {
                value.retain_inverse_entry(link)
            } else {
                value.retain_negation_entry(link)
            }
        };
        let lookup = || {
            if inverse {
                value.retained_inverse()
            } else {
                value.retained_negation()
            }
        };
        let first = make_target();
        let later = make_target();
        let weak = Payload::downgrade(&first.0);
        assert!(install(CachedRationalUnary::Weak(first.0.downgrade())));
        assert!(install(CachedRationalUnary::Strong(later.clone())));
        assert!(Payload::ptr_eq(&lookup().unwrap().0, &first.0));
        drop(first);
        assert!(weak.upgrade().is_none());
        let result = if inverse {
            assert!(lookup().is_none());
            value.clone().inverse().unwrap()
        } else {
            assert!(Payload::ptr_eq(&lookup().unwrap().0, &later.0));
            -&value
        };
        let reference = exact_reference(&value);
        let expected = if inverse {
            reference.recip()
        } else {
            -reference
        };
        assert_eq!(exact_reference(&result), expected);
        assert!(Payload::ptr_eq(&(&value + &other).0, &sum.0));
    }
}

/// Observe live unary and directed binary hits after a square-first layout
/// shifts both binary entries and both unary links into later slots. Each
/// lookup must reuse its exact target once without materializing a temporary.
#[cfg(feature = "dispatch-trace")]
#[test]
fn square_first_cache_preserves_late_relation_dispatch() {
    use crate::dispatch_trace::{reset, take_trace, with_recording};

    let value = Rational::new(65);
    let other = Rational::new(66);
    value.retain_square_reduction(&Rational::one(), &Rational::new(65));
    let product = Rational::new(4290);
    let difference = Rational::new(-1);
    assert!(Rational::retain_linear(
        &value,
        &other,
        CachedRationalLinearKind::Product,
        &product
    ));
    assert!(Rational::retain_linear(
        &value,
        &other,
        CachedRationalLinearKind::OwnerMinusOther,
        &difference,
    ));
    let inverse = value.clone().inverse().unwrap();
    let negative = -&value;
    reset();
    let results = with_recording(|| {
        [
            &value * &other,
            &value - &other,
            value.clone().inverse().unwrap(),
            -&value,
            inverse.clone().inverse().unwrap(),
            -&negative,
        ]
    });
    let trace = take_trace();
    for (actual, expected) in
        results
            .iter()
            .zip([&product, &difference, &inverse, &negative, &value, &value])
    {
        assert!(Payload::ptr_eq(&actual.0, &expected.0));
    }
    assert_eq!(
        trace.path_count("rational", "mul", "retained-secondary-product"),
        1
    );
    assert_eq!(
        trace.path_count("rational", "linear", "retained-difference"),
        1
    );
    assert_eq!(trace.path_count("rational", "inverse", "retained"), 2);
    assert_eq!(trace.path_count("rational", "neg", "retained"), 2);
    assert_eq!(trace.rational.temporary_rationals, 0);
}

/// Reversing an axis with a published opposite can borrow the pool in
/// either direction. An independent source must stay free of cache links.
/// A previously retained negative still wins, and a marked fraction
/// representing the same integer must keep its unreduced factors.
#[cfg(feature = "dispatch-trace")]
#[test]
fn pooled_integer_negation_respects_retained_and_lazy_storage() {
    use crate::dispatch_trace::{reset, take_trace, with_recording};

    for sign in [Plus, Minus] {
        let pooled = Rational::new(if sign == Plus { -2 } else { 2 });
        let axis = Rational::from_parts_raw(sign, 2_u8.into(), BigUint::one());
        reset();
        let result = with_recording(|| -&axis);
        let trace = take_trace();
        assert_eq!(trace.path_count("rational", "neg", "pooled-integer"), 1);
        assert_eq!(trace.operation_count("rational", "neg"), 1);
        assert_eq!(trace.rational.temporary_rationals, 0);
        assert_eq!(exact_reference(&result), -exact_reference(&axis));
        assert!(Payload::ptr_eq(&result.0, &pooled.0));
        assert!(axis.linear_cache.get().is_none());

        let prior = Rational::from_parts_raw(-sign, 2_u8.into(), BigUint::one());
        axis.retain_negation_pair(&prior);
        reset();
        let result = with_recording(|| -&axis);
        let trace = take_trace();
        assert_eq!(trace.path_count("rational", "neg", "retained"), 1);
        assert_eq!(trace.operation_count("rational", "neg"), 1);
        assert!(Payload::ptr_eq(&result.0, &prior.0));

        let lazy = Rational::from_parts_raw_unreduced(sign, 6_u8.into(), 3_u8.into());
        let reversed = -&lazy;
        assert!(reversed.is_internally_unreduced());
        assert_eq!(reversed.sign, -sign);
        assert_eq!(reversed.numerator, lazy.numerator);
        assert_eq!(reversed.denominator, lazy.denominator);
    }
}

/// Check directed subtraction after one lazy reduction of -5/5. Each warm
/// difference must still report one temporary, without a retained negation,
/// word fallback or additional reduction. Compare the value independently
/// before checking that both orientations reuse the appropriate signed pool.
#[cfg(feature = "dispatch-trace")]
#[test]
fn opposite_units_preserve_lazy_reduction_and_dispatch() {
    use crate::dispatch_trace::{reset, take_trace, with_recording};

    for sign in [1, -1] {
        let one = Rational::one();
        let negative = Rational::from_parts_raw_unreduced(Minus, 5_u8.into(), 5_u8.into());
        let (left, right) = if sign > 0 {
            (&one, &negative)
        } else {
            (&negative, &one)
        };
        let pooled = Rational::new(2 * sign);
        for cold in [1, 0] {
            reset();
            let result = with_recording(|| left - right);
            let trace = take_trace();
            assert_eq!(
                trace.path_count("rational", "canonicalization", "lazy-internal-coordinate"),
                cold
            );
            assert_eq!(trace.rational.temporary_rationals, 1 + cold);
            assert_eq!(trace.rational.reductions, cold);
            assert_eq!(trace.rational.gcds, cold);
            assert_eq!(trace.operation_count("rational", "neg"), 0);
            assert_eq!(trace.operation_count("rational", "sub"), 0);
            assert_eq!(
                exact_reference(&result),
                exact_reference(left) - exact_reference(right)
            );
            assert!(Payload::ptr_eq(&result.0, &pooled.0));
        }
    }
}

/// The fixed point of the unit complement is exactly one half. Reusing
/// its owner must preserve the input's lifetime and directed subtraction
/// on both sides of the midpoint, including when the result is negated.
#[test]
fn midpoint_complement_shares_only_the_exact_fixed_point() {
    let one = Rational::one();
    for (sign, n, d) in [
        (Plus, 1_u8, 2_u8),
        (Plus, 63, 127),
        (Plus, 64, 127),
        (Minus, 1, 2),
    ] {
        let value = Rational::from_parts_raw(sign, n.into(), d.into());
        let witness = Payload::downgrade(&value.0);
        let expected = exact_reference(&one) - exact_reference(&value);
        for result in [
            &one - &value,
            TransientArithmetic::ReuseOnly.run(|| &one - &value),
        ] {
            assert_eq!(exact_reference(&result), expected);
            assert_eq!(Payload::ptr_eq(&value.0, &result.0), sign == Plus && d == 2);
            let reversed = -result;
            assert_eq!(exact_reference(&reversed), -expected.clone());
            assert_eq!(exact_reference(&(&value - &one)), -expected.clone());
        }
        drop(value);
        assert!(witness.upgrade().is_none());
    }
}

/// A marked half must be reduced once. Replaying its complement shares
/// the canonical value and still counts one logical rational temporary.
#[cfg(feature = "dispatch-trace")]
#[test]
fn midpoint_complement_after_lazy_reduction() {
    use crate::dispatch_trace::{reset, take_trace, with_recording};
    let one = Rational::one();
    let half = Rational::from_parts_raw_unreduced(Plus, 5_u8.into(), 10_u8.into());
    for cold in [1, 0] {
        reset();
        let result = with_recording(|| &one - &half);
        let trace = take_trace();
        assert_eq!(
            trace.path_count("rational", "canonicalization", "lazy-internal-coordinate"),
            cold
        );
        assert_eq!(trace.rational.temporary_rationals, 1 + cold);
        assert_eq!(trace.rational.reductions, cold);
        assert_eq!(trace.rational.gcds, cold);
        assert_eq!(trace.operation_count("rational", "neg"), 0);
        assert_eq!(trace.operation_count("rational", "sub"), 0);
        assert_eq!(
            exact_reference(&result),
            num::BigRational::new(1.into(), 2.into())
        );
        assert!(Payload::ptr_eq(&result.0, &half.canonicalized_ref().0));
        assert!(!Payload::ptr_eq(&result.0, &half.0));
    }
}

/// Temporary translations can share a published signed integer. Check
/// both directions, both ends of the pool, wider neighbors and the zero
/// crossing. Ordinary differences retain their original ownership.
#[test]
fn transient_unit_difference_preserves_direction_and_lifetime() {
    let one = Rational::one();
    for n in (-66_i64..=66).chain([-256, -255, 255, 256, i64::MAX]) {
        let x = Rational::from_bigint(n.into());
        let source = Payload::downgrade(&x.0);
        for (left, right, value) in [(&x, &one, n - 1), (&one, &x, 1 - n)] {
            let owner = Rational::new(value);
            let expected = exact_reference(left) - exact_reference(right);
            let ordinary = left - right;
            let temporary = TransientArithmetic::ReuseOnly.run(|| left - right);
            let later = left - right;
            for result in [&ordinary, &temporary, &later] {
                assert_eq!(exact_reference(result), expected);
            }
            if (2..=64).contains(&value.abs()) {
                assert!(Payload::ptr_eq(&temporary.0, &owner.0), "{n} to {value}");
                if n != -1 {
                    assert!(!Payload::ptr_eq(&ordinary.0, &owner.0));
                    assert!(!Payload::ptr_eq(&later.0, &owner.0));
                }
            }
        }
        drop(x);
        if n.abs() > 1 {
            assert!(source.upgrade().is_none());
        }
    }
}

/// A marked integer must be reduced before reading either translation.
/// A published result counts as one logical temporary with no negation.
#[cfg(feature = "dispatch-trace")]
#[test]
fn transient_unit_difference_after_lazy_reduction() {
    use crate::dispatch_trace::{reset, take_trace, with_recording};
    let one = Rational::one();
    for (sign, expected) in [(Plus, 2), (Minus, -4)] {
        for reverse in [false, true] {
            let input = Rational::from_parts_raw_unreduced(sign, 15_u8.into(), 5_u8.into());
            let owner = Rational::new(if reverse { -expected } else { expected });
            let (left, right) = if reverse {
                (&one, &input)
            } else {
                (&input, &one)
            };
            for cold in [1, 0] {
                reset();
                let result = with_recording(|| TransientArithmetic::ReuseOnly.run(|| left - right));
                let trace = take_trace();
                assert_eq!(
                    trace.path_count("rational", "canonicalization", "lazy-internal-coordinate"),
                    cold
                );
                assert_eq!(trace.rational.temporary_rationals, 1 + cold);
                assert_eq!(trace.rational.reductions, cold);
                assert_eq!(trace.rational.gcds, cold);
                assert_eq!(trace.operation_count("rational", "neg"), 0);
                assert_eq!(trace.operation_count("rational", "sub"), 0);
                assert!(Payload::ptr_eq(&result.0, &owner.0));
            }
        }
    }
}

/// A permanent payload has one stable key, never admits an exclusive
/// edit, and cannot be consumed even after every local clone is dropped.
#[test]
fn identity_owners_are_permanently_shared() {
    assert_eq!(size_of::<Rational>(), size_of::<usize>());
    assert_eq!(size_of::<Option<WeakPayload>>(), size_of::<usize>());
    for value in [Rational::zero(), Rational::one(), Rational::minus_one()] {
        let key = value.0.downgrade();
        let address = value.storage_identity();
        let expected = exact_reference(&value);
        assert!(value.0.clone().try_unwrap().is_err());
        assert!(
            value
                .0
                .clone()
                .update_unique(|_| panic!("static edit"))
                .is_err()
        );
        let (sign, n, d) = value.into_parts();
        assert_eq!(
            num::BigRational::new(BigInt::from_biguint(sign, n), d.into()),
            expected
        );
        let recovered = Rational(key.upgrade().unwrap());
        assert_eq!(recovered.storage_identity(), address);
        assert_eq!(exact_reference(&recovered), expected);
    }
}

/// A raw weak key prevents sign mutation but permits taking the limbs.
/// Upgrades must keep the old sign and must stop after the last owner.
#[test]
fn dynamic_owners_preserve_weak_aliases() {
    let source = Rational::new(257);
    let key = source.0.downgrade();
    let shared = source.clone();
    assert!(shared.0.update_unique(|_| panic!("aliased edit")).is_err());
    let negative = -source;
    assert_eq!(negative, Rational::new(-257));
    assert!(key.upgrade().is_none());

    let other = Rational::new(257);
    let address = other.storage_identity();
    let negative = -other;
    assert_eq!(negative.storage_identity(), address);
    let key = negative.0.downgrade();
    let alias = Rational(key.upgrade().unwrap());
    let positive = -negative;
    assert_eq!(positive, Rational::new(257));
    assert_eq!(alias, Rational::new(-257));
    assert_eq!(alias.storage_identity(), address);
    drop(positive);
    let (sign, numerator, denominator) = alias.into_parts();
    assert_eq!(
        (sign, numerator, denominator),
        (Minus, 257_u32.into(), BigUint::one())
    );
    assert!(key.upgrade().is_none());
}

/// Transfer the last dynamic owner to a worker. An upgraded key may
/// outlive it, but further upgrades must fail once both owners vanish.
#[test]
fn dynamic_owners_cross_thread_handoff() {
    let source = Rational::new(257);
    let key = source.0.downgrade();
    std::thread::scope(|scope| {
        let alias = Rational(key.upgrade().unwrap());
        scope.spawn(move || drop(source)).join().unwrap();
        assert!(key.upgrade().is_some());
        assert_eq!(alias, Rational::new(257));
    });
    assert!(key.upgrade().is_none());
}

/// Every admitted signed key must identify its own reduced value, with
/// the same payload on retry. Check both sign tables and the boundaries
/// between integer, unit dyadic, other dyadic and non-dyadic rows.
#[test]
fn small_pool_keys_are_injective() {
    use num::Integer;
    let mut keys = std::collections::HashSet::new();
    let mut check = |sign: Sign, numerator: u128, denominator: u128, value: Rational| {
        assert_eq!(value.sign, sign);
        assert_eq!(value.numerator, BigUint::from(numerator));
        assert_eq!(value.denominator, BigUint::from(denominator));
        assert!(keys.insert(value.storage_identity()));
        let source = Rational::from_parts_raw(-sign, numerator.into(), denominator.into());
        let opposite = TransientArithmetic::ReuseOnly.run(|| -&source);
        assert!(Payload::ptr_eq(&opposite.0, &value.0));
        assert!(source.linear_cache.get().is_none());
        let weak = value.0.downgrade();
        let key = value.storage_identity();
        drop(value);
        assert_eq!(Rational(weak.upgrade().unwrap()).storage_identity(), key);
    };
    for sign in [Plus, Minus] {
        for n in 2..=64 {
            check(sign, n, 1, Rational::small_integer(sign, n).unwrap());
        }
        for shift in 1..=63 {
            let d = 1_u128 << shift;
            for n in (1..=63).step_by(2) {
                check(
                    sign,
                    n,
                    d,
                    Rational::small_reduced_fraction(sign, n, d).unwrap(),
                );
            }
        }
        for d in 3_u128..=63 {
            if d.is_power_of_two() {
                continue;
            }
            for n in 1_u128..=63 {
                if n.gcd(&d) == 1 {
                    let value = Rational::small_reduced_fraction(sign, n, d).unwrap();
                    let warm = Rational::small_reduced_fraction(sign, n, d).unwrap();
                    assert_eq!(value.storage_identity(), warm.storage_identity());
                    check(sign, n, d, value);
                }
            }
        }
        assert!(Rational::small_integer(sign, 65).is_none());
        assert!(Rational::small_reduced_fraction(sign, 1, 1_u128 << 64).is_none());
        assert!(Rational::small_reduced_fraction(sign, 65, 2).is_none());
        assert!(Rational::small_reduced_fraction(sign, 64, 3).is_none());
        assert!(Rational::small_reduced_fraction(sign, 1, 65).is_none());
    }
}

/// Bound static storage by the original six tables, including unused
/// positions. The cap covers slots and inline payloads on the current
/// target. It excludes retained graphs and any heap-backed entries.
#[test]
fn small_pool_tables_fit_previous_storage() {
    let previous = 2 * (63 + 32 * 63 + 63 * 63) * size_of::<OnceLock<Rational>>();
    let current = size_of_val(&SMALL_POSITIVE_RATIONALS)
        + size_of_val(&SMALL_NEGATIVE_RATIONALS)
        + size_of_val(&POSITIVE_UNIT_DYADICS)
        + size_of_val(&NEGATIVE_UNIT_DYADICS)
        + size_of_val(&POSITIVE_FRACTIONS)
        + size_of_val(&NEGATIVE_FRACTIONS)
        + size_of_val(&SMALL_POSITIVE_DYADICS)
        + size_of_val(&SMALL_NEGATIVE_DYADICS)
        + size_of_val(&SMALL_POSITIVE_GENERAL_RATIONALS)
        + size_of_val(&SMALL_NEGATIVE_GENERAL_RATIONALS);
    assert!(current <= previous, "{current} > {previous}");
}

/// Race first publication for each storage class using isolated slots.
/// A transient miss must skip construction. Even if multiple writers build
/// a box, every reader must observe the same fully initialized owner.
#[test]
fn signed_pool_publication_preserves_one_winner() {
    /// Independent inline slot so other tests cannot prewarm it.
    static INLINE: OnceLock<RationalData> = OnceLock::new();
    /// Independent boxed slot retained for all racing readers.
    static BOXED: CompactOnceBox<RationalData> = CompactOnceBox::new();
    for slot in [SmallSlot::Inline(&INLINE), SmallSlot::Boxed(&BOXED)] {
        TransientArithmetic::ReuseOnly.run(|| {
            assert!(slot.publish(|| panic!("transient publication")).is_none());
        });
        assert!(slot.get().is_none());
        let ready = Barrier::new(4);
        std::thread::scope(|scope| {
            let writers = std::array::from_fn::<_, 4, _>(|_| {
                scope.spawn(|| {
                    ready.wait();
                    slot.publish(|| RationalData::protected(Minus, 7_u8.into(), 11_u8.into()))
                        .unwrap()
                })
            });
            for writer in writers {
                let value = writer.join().unwrap();
                assert!(std::ptr::eq(value, slot.get().unwrap()));
                assert_eq!(value.sign, Minus);
                assert_eq!(value.numerator, BigUint::from(7_u8));
                assert_eq!(value.denominator, BigUint::from(11_u8));
            }
        });
    }
}

/// Ordinary private integer sources keep their own result owners. Previously
/// published endpoints may be borrowed during transient arithmetic.
/// An ordinary x − 1 keeps a private result even when x is permanent.
/// Check independent fractions and both operand orders.
#[test]
fn published_unit_shifts_preserve_private_sources() {
    let one = Rational::one();
    for n in (-64_i64..=-2).chain(2..=64) {
        let pooled = Rational::new(n);
        let private = Rational::from_bigint(n.into());
        assert!(pooled.0.is_permanent());
        assert!(!private.0.is_permanent());
        let weak = private.0.downgrade();
        let successor = Rational::new(n + 1);
        let predecessor = Rational::new(n - 1);
        let complement = Rational::new(1 - n);
        let shift = |x: &Rational| [&one + x, x + &one, x - &one, &one - x];
        let permanent = shift(&pooled);
        let ordinary = shift(&private);
        let transient = TransientArithmetic::ReuseOnly.run(|| shift(&private));
        drop(private);
        assert!(weak.upgrade().is_none());
        for (i, expected) in [&successor, &successor, &predecessor, &complement]
            .into_iter()
            .enumerate()
        {
            for group in [&permanent, &ordinary, &transient] {
                assert_eq!(exact_reference(&group[i]), exact_reference(expected));
            }
            if expected.0.is_permanent() && !expected.is_one() && !expected.is_minus_one() {
                assert_eq!(Payload::ptr_eq(&permanent[i].0, &expected.0), i != 2);
                assert!(Payload::ptr_eq(&transient[i].0, &expected.0));
                assert!(!Payload::ptr_eq(&ordinary[i].0, &expected.0));
            }
        }
    }
}

/// Complements preserve sign on either side of one and fall back to
/// unbounded parts when the denominator or signed word sum is too wide.
#[cfg(feature = "dispatch-trace")]
#[test]
fn unit_complement_uses_checked_signed_words() {
    use crate::dispatch_trace::{reset, take_trace, with_recording};

    let one = Rational::one();
    for (n, d, words) in [
        (1.into(), 3_u8.into(), 1),
        (2.into(), 3_u8.into(), 1),
        (7.into(), 3_u8.into(), 1),
        ((-7).into(), 3_u8.into(), 1),
        ((-1).into(), BigUint::one() << 129_usize, 0),
        (-BigInt::from(u128::MAX), 2_u8.into(), 0),
    ] {
        let value = Rational::from_bigint_fraction(n, d).unwrap();
        let expected = exact_reference(&one) - exact_reference(&value);
        for transient in [false, true] {
            reset();
            let result = with_recording(|| {
                if transient {
                    TransientArithmetic::ReuseOnly.run(|| &one - &value)
                } else {
                    &one - &value
                }
            });
            let trace = take_trace();
            assert_eq!(
                trace.path_count("rational", "unit-shift", "word-complement"),
                words
            );
            assert_eq!(trace.operation_count("rational", "neg"), 0);
            assert_eq!(trace.rational.temporary_rationals, 1);
            assert_eq!(exact_reference(&result), expected);
        }
    }

    let four = Rational::new(4);
    let three = Rational::new(3);
    reset();
    let result = with_recording(|| {
        let predecessor = TransientArithmetic::ReuseOnly.run(|| &four - &one);
        [predecessor, &one + &three, &three + &one, &one - &four]
    });
    let trace = take_trace();
    assert_eq!(
        trace.path_count("rational", "unit-shift", "published-integer"),
        3
    );
    assert_eq!(
        trace.path_count("rational", "unit-shift", "word-complement"),
        1
    );
    assert_eq!(trace.operation_count("rational", "unit-shift"), 4);
    assert_eq!(trace.rational.temporary_rationals, 4);
    assert_eq!(result, [3, 4, 4, -3].map(Rational::new));
}

/// Signed small integer factors must reconstruct their source. Check
/// every magnitude in the integer pool against an independent search for
/// its largest square divisor, including marked and private inputs.
#[test]
fn small_signed_integer_factors_and_reciprocals() {
    for sign in [Plus, Minus] {
        for n in 1_u64..=65 {
            let root = (1..=8).rev().find(|i| n % (i * i) == 0).unwrap();
            let residual = n / (root * root);
            let input = Rational::from_primitive_integer(sign, n.into());
            let lazy = Rational::from_parts_raw_unreduced(sign, (3 * n).into(), 3_u8.into());
            for value in [input.clone(), lazy] {
                let (a, b) = value.clone().extract_square_reduced();
                assert_eq!(a, Rational::from_primitive_integer(Plus, root.into()));
                assert_eq!(b, Rational::from_primitive_integer(sign, residual.into()));
                assert_eq!(
                    exact_reference(&a).pow(2) * exact_reference(&b),
                    exact_reference(&input)
                );
                let reciprocal = value.inverse().unwrap();
                assert_eq!(
                    exact_reference(&reciprocal),
                    exact_reference(&input).recip()
                );
                assert_eq!(reciprocal.inverse().unwrap(), input);
            }
            if n <= 64 {
                let (a, b) = input.clone().extract_square_reduced();
                assert!(a.0.is_permanent() && b.0.is_permanent());
                if n >= 2 {
                    assert!(input.inverse().unwrap().0.is_permanent());
                }
            }
        }
    }
}

/// Isolated slots expose misses independently of the process-wide tables.
/// Neither nesting order may relax a reuse-only scope. Unwinding restores
/// the enclosing permission and cannot unpublish an admitted integer.
#[test]
fn transient_integer_scope_respects_enclosing_limits() {
    use TransientArithmetic::{InternIntegers, ReuseOnly};

    /// This test alone controls the cold integer and its retained links.
    static INTEGER: OnceLock<RationalData> = OnceLock::new();
    /// An inline fraction must remain empty even when integer writes are allowed.
    static FRACTION: OnceLock<RationalData> = OnceLock::new();
    /// A larger fraction must not allocate a shared payload.
    static BOXED: CompactOnceBox<RationalData> = CompactOnceBox::new();

    let read = || {
        Rational::small_pool_entry(SmallSlot::Integer(&INTEGER), || {
            RationalData::protected(Minus, 37_u8.into(), BigUint::one())
        })
    };
    ReuseOnly.run(|| {
        assert!(InternIntegers.run(read).is_none());
        assert!(read().is_none());
    });
    let owner = std::panic::catch_unwind(|| {
        InternIntegers.run(|| {
            let stopped = std::panic::catch_unwind(|| {
                ReuseOnly.run(|| {
                    assert!(read().is_none());
                    assert!(InternIntegers.run(read).is_none());
                    panic!("stop inner scope");
                });
            });
            assert_eq!(
                stopped.unwrap_err().downcast_ref::<&str>(),
                Some(&"stop inner scope")
            );
            assert!(INTEGER.get().is_none());
            let value = read().unwrap();
            assert!(value.0.is_permanent());
            assert!(!Rational::may_retain(&value, &Rational::one()));
            for slot in [SmallSlot::Inline(&FRACTION), SmallSlot::Boxed(&BOXED)] {
                assert!(slot.publish(|| panic!("fraction publication")).is_none());
            }
            panic!("stop outer scope");
        })
    });
    assert_eq!(
        owner.unwrap_err().downcast_ref::<&str>(),
        Some(&"stop outer scope")
    );
    let value = read().unwrap();
    assert!(Rational::may_retain(&value, &Rational::one()));
    assert!(value.linear_cache.get().is_none());
    assert!(Payload::ptr_eq(&value.0, &ReuseOnly.run(read).unwrap().0));
    assert!(FRACTION.get().is_none());
    assert!(BOXED.get().is_none());
}

/// Each transient shift has the same exact sign and magnitude as direct
/// reference arithmetic, including the transition to a private owner at 65.
#[test]
fn transient_integer_shifts_cover_both_pool_boundaries() {
    for n in -66_i64..=66 {
        let input = Rational::new(n);
        let one = Rational::one();
        let results = TransientArithmetic::InternIntegers
            .run(|| [&input + &one, &input - &one, &one - &input, -&input]);
        for (actual, expected) in results.into_iter().zip([n + 1, n - 1, 1 - n, -n]) {
            assert_eq!(
                exact_reference(&actual),
                num::BigRational::from_integer(expected.into())
            );
            assert_eq!(
                actual.0.is_permanent(),
                expected.unsigned_abs() <= 64,
                "input {n} result {expected}"
            );
        }
    }
}

/// Cross zero in both directions, exceed the numerator pool and
/// rationalize incomplete squares. Private operands stay independent
/// even after publishing both the input and all eligible outputs.
#[test]
fn permanent_fraction_shifts_and_square_factors() {
    let one = Rational::one();
    for sign in [Plus, Minus] {
        for (n, d) in [
            (1_u64, 2_u64),
            (3, 2),
            (9, 4),
            (4, 9),
            (1, 4),
            (63, 2),
            (1, 1 << 62),
        ] {
            let x = Rational::small_reduced_fraction(sign, n.into(), d.into()).unwrap();
            let private = Rational::from_parts_raw(sign, n.into(), d.into());
            let reference = exact_reference(&x);
            let shifted = [&one + &x, &x + &one, &x - &one];
            for (i, value) in shifted.iter().enumerate() {
                let expected = if i == 2 {
                    &reference - num::BigRational::one()
                } else {
                    &reference + num::BigRational::one()
                };
                assert_eq!(exact_reference(value), expected);
                assert_eq!(
                    value.0.is_permanent(),
                    expected.numer().magnitude() <= &63_u8.into()
                );
            }
            let ordinary = [&one + &private, &private + &one, &private - &one];
            assert_eq!(ordinary, shifted);
            assert!(ordinary.iter().all(|value| !value.0.is_permanent()));

            let (a, b) = x.extract_square_reduced();
            assert_eq!(exact_reference(&a).pow(2) * exact_reference(&b), reference);
            assert_eq!(a.sign(), Plus);
            assert!(b.denominator().is_one());
            let square = n.isqrt().pow(2) == n && d.isqrt().pow(2) == d;
            assert_eq!(a.0.is_permanent(), square);
            assert_eq!(b.0.is_permanent(), square);
            assert_eq!(private.extract_square_reduced(), (a, b));
        }
    }
}

/// Count the arithmetic for a folded cubic's midpoint and chord.
/// Direct extraction bypasses any previously retained reduction.
#[cfg(feature = "dispatch-trace")]
#[test]
fn folded_fraction_dispatch() {
    use crate::dispatch_trace::{reset, take_trace, with_recording};

    let half = Rational::small_reduced_fraction(Plus, 1, 2).unwrap();
    let square = Rational::small_reduced_fraction(Plus, 9, 4).unwrap();
    let one = Rational::one();
    reset();
    let (peak, step, factors) = with_recording(|| {
        let peak = &one + &half;
        let step = &peak - &one;
        (peak, step, square.extract_square_reduced())
    });
    let trace = take_trace();
    assert_eq!(
        trace.path_count("rational", "unit-shift", "word-fraction"),
        2
    );
    assert_eq!(
        trace.path_count("rational", "word-result", "cached-small-dyadic"),
        2
    );
    assert_eq!(
        trace.path_count("rational", "square_extraction", "pooled-fraction"),
        1
    );
    assert_eq!(trace.rational.temporary_rationals, 4);
    assert_eq!(peak, Rational::fraction(3, 2).unwrap());
    assert_eq!(step, half);
    assert_eq!(factors, (peak, one));
}
