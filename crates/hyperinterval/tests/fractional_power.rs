//! Grid tightness, real-domain coverage, resource refusal and replay of rational-exponent images.
#![cfg(feature = "dyadic")]
/// Release MPFR caches on the oracle thread.
#[cfg(not(target_env = "msvc"))]
#[path = "../../hyperreal/tests/support/mpfr.rs"]
mod mpfr_cache;
use hyperinterval::{
    DomainCoverage, DyadicBudget, DyadicInterval, ExtendedInterval as E, IntervalError,
    IntervalSet2,
};
use num_bigint::BigInt;
/// Supply the common bit and work allowances for the qualification cases.
fn budget() -> DyadicBudget {
    DyadicBudget::new(32768, 10_000_000_000_000)
}
/// Construct a closed dyadic source or expected range from signed grid coordinates.
fn d(a: i64, b: i64, e: i32) -> DyadicInterval {
    DyadicInterval::new(a.into(), b.into(), e).unwrap()
}
/// Require a perfect cube to recover an exact point on a finer requested grid.
#[test]
fn cube_root_of_eight_is_exact() {
    let x = DyadicInterval::point(8.into(), 0).unwrap();
    let result = x
        .pow_rational(
            &1.into(),
            &3.into(),
            -64,
            &mut DyadicBudget::new(4096, 1_000_000_000),
        )
        .unwrap();
    assert_eq!(
        result.range.components()[0].as_finite(),
        Some(&DyadicInterval::point(2.into(), 0).unwrap())
    );
}

/// Check the two adjacent coarse grid points enclosing the constant one.
#[test]
fn zero_exponent_obeys_the_requested_coarse_grid() {
    let result = d(-3, 5, 0)
        .pow_rational(&0.into(), &7.into(), 4, &mut budget())
        .unwrap();
    assert_eq!(result.range.components(), &[E::from_finite(d(0, 1, 4))]);
}

/// Check reduction before domain selection, limits on unbounded inputs and both rays around a pole.
#[test]
fn reduced_exponents_domains_poles_and_limits() {
    let split = d(-8, 8, 0)
        .pow_rational(&(-1).into(), &3.into(), -32, &mut budget())
        .unwrap();
    assert_eq!(split.domain, DomainCoverage::Partial);
    assert_eq!(
        split.range,
        IntervalSet2::new(
            E::below(d(-1, -1, -1)).unwrap(),
            E::above(d(1, 1, -1)).unwrap(),
            &mut budget()
        )
        .unwrap()
    );
    for (n, q) in [(2, 6), (-2, -6), (3, 9), (5, 15)] {
        let result = d(-8, 27, 0)
            .pow_rational(&n.into(), &q.into(), -32, &mut budget())
            .unwrap();
        assert_eq!(result.domain, DomainCoverage::Complete);
        assert_eq!(result.range.components(), &[E::from_finite(d(-2, 3, 0))]);
    }
    for (n, q) in [(1, 2), (2, 4), (-1, -2)] {
        let result = d(-8, 4, 0)
            .pow_rational(&n.into(), &q.into(), -32, &mut budget())
            .unwrap();
        assert_eq!(result.domain, DomainCoverage::Partial);
        assert_eq!(result.range.components(), &[E::from_finite(d(0, 2, 0))]);
        assert_eq!(
            d(-8, -1, 0).pow_rational(&n.into(), &q.into(), 0, &mut budget()),
            Err(IntervalError::EmptyDomain)
        );
    }
    assert_eq!(
        d(-8, 27, 0)
            .pow_rational(&2.into(), &3.into(), -32, &mut budget())
            .unwrap()
            .range
            .components(),
        &[E::from_finite(d(0, 9, 0))]
    );
    assert_eq!(
        d(0, 0, 0).pow_rational(&(-1).into(), &3.into(), 0, &mut budget()),
        Err(IntervalError::EmptyDomain)
    );
    assert!(
        DyadicInterval::empty()
            .pow_rational(&1.into(), &3.into(), i32::MIN, &mut DyadicBudget::new(0, 0))
            .unwrap()
            .range
            .is_empty()
    );
    assert_eq!(
        DyadicInterval::empty().pow_rational(&0.into(), &0.into(), 0, &mut DyadicBudget::new(0, 0)),
        Err(IntervalError::ContainsZero)
    );
    assert_eq!(
        d(0, 0, 0)
            .pow_rational(&0.into(), &7.into(), i32::MIN, &mut budget())
            .unwrap()
            .range
            .components(),
        &[E::from_finite(d(1, 1, 0))]
    );
    let entire = E::<DyadicInterval>::entire()
        .pow_rational(&(-2).into(), &3.into(), -32, &mut budget())
        .unwrap();
    assert_eq!(entire.domain, DomainCoverage::Partial);
    assert_eq!(entire.range.components(), &[E::above(d(0, 0, 0)).unwrap()]);
}

/// Exercise perfect roots, huge exponents of one and outward bounds at both stored scale limits.
#[test]
fn compact_exact_roots_extreme_scales_and_arbitrary_exponents() {
    for e in [i32::MIN, -1074, 0, i32::MAX - 1] {
        let source = d(1, 1, e);
        let result = source
            .pow_rational(&1.into(), &2.into(), i32::MIN, &mut budget())
            .unwrap();
        assert_eq!(result.range.components(), &[E::from_finite(d(1, 1, e / 2))]);
    }
    let huge: BigInt = BigInt::from(1) << 512usize;
    for n in [huge.clone(), &huge + 1, -&huge - 1] {
        let result = d(1, 1, 0)
            .pow_rational(&n, &(&huge + 3), i32::MIN, &mut budget())
            .unwrap();
        assert_eq!(result.range.components(), &[E::from_finite(d(1, 1, 0))]);
    }
    let result = d(2, 2, 0)
        .pow_rational(&1.into(), &(&huge + 1), 0, &mut budget())
        .unwrap();
    assert_eq!(result.range.components(), &[E::from_finite(d(1, 2, 0))]);
    let result = d(1, 1, i32::MIN)
        .pow_rational(&3.into(), &1.into(), -64, &mut budget())
        .unwrap();
    assert_eq!(result.range.components(), &[E::from_finite(d(0, 1, -64))]);
    let result = d(1, 1, i32::MIN)
        .pow_rational(&(-1).into(), &1.into(), i32::MAX, &mut budget())
        .unwrap();
    assert_eq!(
        result.range.components(),
        &[E::from_finite(d(2, 2, i32::MAX))]
    );
}

/// Keep a grid-exact result when its natural exponent exceeds the stored exponent ceiling.
#[test]
fn exact_powers_above_the_storage_ceiling_keep_compact_mantissas() {
    // (2^e)^(3/2) = 2^(MAX+2), and 9^(3/2) = 27.
    let e = 1_431_655_766;
    let source = d(1, 9, e);
    let expected = d(4, 108, i32::MAX);
    for grid in [i32::MIN, -32, 0, i32::MAX] {
        let image = source
            .pow_rational(&3.into(), &2.into(), grid, &mut budget())
            .unwrap();
        assert_eq!(image.domain, DomainCoverage::Complete);
        assert_eq!(
            image.range.components(),
            &[E::from_finite(expected.clone())]
        );
        let recovered = image.range.components()[0]
            .pow_rational(&2.into(), &3.into(), i32::MIN, &mut budget())
            .unwrap();
        assert_eq!(recovered.domain, DomainCoverage::Complete);
        assert_eq!(
            recovered.range.components(),
            &[E::from_finite(source.clone())]
        );

        let reciprocal = d(-1, -1, i32::MIN)
            .pow_rational(&(-1).into(), &1.into(), grid, &mut budget())
            .unwrap();
        assert_eq!(reciprocal.domain, DomainCoverage::Complete);
        assert_eq!(
            reciprocal.range.components(),
            &[E::from_finite(d(-2, -2, i32::MAX))]
        );
    }

    // The squared value is 2^(MAX+129). Its smallest storable mantissa
    // needs 130 bits. A wider budget admits it.
    let source = d(1, 1, 1_073_741_888);
    let square =
        |budget: &mut DyadicBudget| source.pow_rational(&2.into(), &1.into(), i32::MIN, budget);
    assert_eq!(
        square(&mut DyadicBudget::new(129, u64::MAX)),
        Err(IntervalError::SizeExhausted)
    );
    let image = square(&mut DyadicBudget::new(256, 1 << 30)).unwrap();
    let expected = DyadicInterval::point(BigInt::from(1) << 129usize, i32::MAX).unwrap();
    assert_eq!(image.domain, DomainCoverage::Complete);
    assert_eq!(image.range.components(), &[E::from_finite(expected)]);
}

/// Distinguish size refusal from shift overflow, then bracket the compact reciprocal's work cutoff by one unit.
#[test]
fn compact_power_distinguishes_declared_size_from_unrepresentable_shift() {
    let source = d(1, 1, i32::MAX);
    let exponent = BigInt::from(1_u64 << 33);
    // The exact positive shift is 2^64 - 2^33; quotient storage reserves
    // one additional mantissa bit. Neither test expands that power of two.
    let required_bits = ((i32::MAX as u64) << 33) + 1;
    assert!(required_bits > i64::MAX as u64);
    assert_eq!(
        source.pow_rational(
            &exponent,
            &1.into(),
            0,
            &mut DyadicBudget::new(required_bits - 1, u64::MAX),
        ),
        Err(IntervalError::SizeExhausted)
    );
    for limit in [required_bits, u64::MAX] {
        assert_eq!(
            source.pow_rational(
                &exponent,
                &1.into(),
                0,
                &mut DyadicBudget::new(limit, u64::MAX),
            ),
            Err(IntervalError::Overflow)
        );
    }
    let negative = -exponent;
    assert_eq!(
        source.pow_rational(
            &negative,
            &1.into(),
            0,
            &mut DyadicBudget::new(128, 100_000),
        ),
        Err(IntervalError::WorkExhausted)
    );
    // Reuse the maintained power-test work allowance; exponent normalization
    // is charged even though the eventual mantissas stay compact.
    let allowance = budget().remaining_work();
    let mut work = DyadicBudget::new(128, allowance);
    let tiny = source
        .pow_rational(&negative, &1.into(), 0, &mut work)
        .unwrap();
    assert_eq!(tiny.domain, DomainCoverage::Complete);
    assert_eq!(tiny.range.components(), &[E::from_finite(d(0, 1, 0))]);
    let consumed = allowance - work.remaining_work();
    assert!(consumed > 100_000);
    // The 34-bit exponent costs 73 quadratic stages. Both endpoints
    // take the sub-grid shortcut, even for this singleton source.
    assert_eq!(consumed, 154_105);
    assert_eq!(
        source.pow_rational(
            &negative,
            &1.into(),
            0,
            &mut DyadicBudget::new(128, consumed - 1),
        ),
        Err(IntervalError::WorkExhausted)
    );
    let mut retry = DyadicBudget::new(128, consumed);
    assert_eq!(
        source
            .pow_rational(&negative, &1.into(), 0, &mut retry)
            .unwrap(),
        tiny
    );
    assert_eq!(retry.remaining_work(), 0);
    eprintln!("compact reciprocal-power completion: {consumed} work units");
}

/// Exhaust work and width separately, retry the original split image and consume each component in further arithmetic.
#[test]
fn shared_work_refusal_retry_and_continued_operations() {
    let source = d(-3, 5, 0);
    let completed = source
        .pow_rational(&(-3).into(), &5.into(), -64, &mut budget())
        .unwrap();
    assert_eq!(
        source.pow_rational(
            &(-3).into(),
            &5.into(),
            -64,
            &mut DyadicBudget::new(32768, 100)
        ),
        Err(IntervalError::WorkExhausted)
    );
    assert_eq!(
        source.pow_rational(
            &(-3).into(),
            &5.into(),
            -64,
            &mut DyadicBudget::new(128, u64::MAX)
        ),
        Err(IntervalError::SizeExhausted)
    );
    assert_eq!(
        source
            .pow_rational(&(-3).into(), &5.into(), -64, &mut budget())
            .unwrap(),
        completed
    );
    let exp = completed.range.exp(-32, &mut budget()).unwrap();
    assert_eq!(exp.domain, DomainCoverage::Complete);
    assert_eq!(completed.domain, DomainCoverage::Partial);
    assert_eq!(exp.range.components().len(), 2);
    for piece in completed.range.components() {
        let square = piece
            .pow_rational(&2.into(), &1.into(), -32, &mut budget())
            .unwrap();
        assert_eq!(square.domain, DomainCoverage::Complete);
        assert!(!square.range.signs().contains_negative());
    }
}

/// Check typed refusal on excessive grid or power growth and completion after exponent reduction.
#[test]
fn extreme_requests_exhaust_declared_reservations() {
    let huge: BigInt = BigInt::from(1) << 512usize;
    for (n, q, p) in [
        (BigInt::from(1), &huge + 1, -1),
        (&huge + 1, BigInt::from(1), -64),
    ] {
        assert_eq!(
            d(2, 2, 0).pow_rational(&n, &q, p, &mut budget()),
            Err(IntervalError::SizeExhausted)
        );
    }
    assert_eq!(
        d(3, 3, 0).pow_rational(&1.into(), &3.into(), i32::MIN, &mut budget()),
        Err(IntervalError::SizeExhausted)
    );
    let reduced = d(-8, 27, 0)
        .pow_rational(&huge, &(&huge * 3), -64, &mut budget())
        .unwrap();
    assert_eq!(reduced.range.components(), &[E::from_finite(d(-2, 3, 0))]);
    let coarse = d(3, 3, i32::MAX)
        .pow_rational(&1.into(), &3.into(), i32::MAX, &mut budget())
        .unwrap();
    assert_eq!(
        coarse.range.components(),
        &[E::from_finite(d(0, 1, i32::MAX))]
    );
}

/// Independent GMP grid and directed MPFR point checks.
#[cfg(not(target_env = "msvc"))]
#[path = "support/power_oracle.rs"]
mod oracle;
/// Compare finite, empty and unbounded branches to GMP and check individual nonzero points with directed MPFR powers.
#[cfg(not(target_env = "msvc"))]
#[test]
fn independent_gmp_roots_domains_and_mpfr_point_bounds() {
    use oracle::End::{Minus as M, Plus as P, Value as V};
    let mut cases = vec![(E::empty(), None), (E::entire(), Some((M, P)))];
    for n in [-8, -1, 0, 1, 8] {
        cases.push((E::below(d(n, n, 0)).unwrap(), Some((M, V(n.into())))));
        cases.push((E::above(d(n, n, 0)).unwrap(), Some((V(n.into()), P))));
        cases.push((E::from_finite(d(n, n, 0)), Some((V(n.into()), V(n.into())))));
    }
    for (a, b) in [(-8, -1), (-8, 0), (-8, 27), (-1, 8), (0, 8), (1, 8)] {
        cases.push((E::from_finite(d(a, b, 0)), Some((V(a.into()), V(b.into())))));
    }
    for (x, qx) in cases {
        for n in -5..=5 {
            for den in [-6, -3, 0, 1, 2, 3, 4, 5, 6] {
                for p in [-64, -8, 0, 4] {
                    oracle::verify(
                        x.pow_rational(&n.into(), &den.into(), p, &mut budget()),
                        &qx,
                        n,
                        den,
                        p,
                    );
                }
            }
        }
    }
    for e in [-1074, -8, 0, 8, 512] {
        for a in [-7, -2, 2, 7] {
            for (n, den) in [(-3, 5), (-2, 3), (1, 3), (3, 5)] {
                let x = d(a, a, e);
                let q = oracle::q(&a, e);
                let result = x
                    .pow_rational(&n.into(), &den.into(), -64, &mut budget())
                    .unwrap();
                oracle::verify(
                    Ok(result.clone()),
                    &Some((V(q.clone()), V(q.clone()))),
                    n,
                    den,
                    -64,
                );
                assert!(oracle::encloses_power(&result.range, &q, n, den as u32));
            }
        }
    }
}

/// Refuse a grid shift of exactly 2^32 before GMP can compare on a wrapped grid.
#[cfg(all(not(target_env = "msvc"), panic = "unwind"))]
#[test]
#[should_panic(expected = "power oracle grid shift exceeds u32")]
fn gmp_oracle_rejects_an_unrepresentable_test_grid() {
    let one = oracle::End::Value(1.into());
    let _ = oracle::expected(&Some((one.clone(), one)), 1, 65536, -65536);
}

/// An even common factor can hide an odd real root on the negative half-line.
#[cfg(not(target_env = "msvc"))]
#[test]
fn directed_oracle_reduces_the_exponent_before_selecting_the_sign() {
    for (n, expected) in [(2, d(-2, -2, 0)), (-2, d(-1, -1, -1))] {
        let result = d(-8, -8, 0)
            .pow_rational(&n.into(), &6.into(), -16, &mut budget())
            .unwrap();
        assert_eq!(result.domain, DomainCoverage::Complete);
        assert_eq!(result.range.components(), &[E::from_finite(expected)]);
        assert!(oracle::encloses_power(&result.range, &(-8).into(), n, 6));
    }
}

/// Use exact rational inputs, including perfect cubes and two nearby 1024-bit ratios on opposite sides of one.
#[cfg(all(feature = "rational", not(target_env = "msvc")))]
#[test]
fn rational_endpoints_retain_exact_source_and_perfect_roots() {
    use hyperinterval::RationalInterval as I;
    use hyperreal::Rational as R;
    use oracle::End::Value as V;
    use rug::Rational as Q;
    for denominator in [1, 3, 7, 65537] {
        for a in [-9, -1, 0, 1, 9] {
            for (n, q) in [(-3, 5), (-1, 3), (1, 2), (2, 3), (3, 2)] {
                let x = I::new(
                    R::fraction(a, denominator).unwrap(),
                    R::fraction(a + 5, denominator).unwrap(),
                )
                .unwrap();
                for p in [-128, -8, 4] {
                    oracle::verify(
                        x.pow_rational(&n.into(), &q.into(), p, &mut budget()),
                        &Some((
                            V(Q::from((a, denominator))),
                            V(Q::from((a + 5, denominator))),
                        )),
                        n,
                        q,
                        p,
                    );
                }
            }
        }
    }
    let x = I::point(R::fraction(8, 27).unwrap());
    let result = x
        .pow_rational(&1.into(), &3.into(), -64, &mut budget())
        .unwrap();
    oracle::verify(
        Ok(result),
        &Some((V(Q::from((8, 27))), V(Q::from((8, 27))))),
        1,
        3,
        -64,
    );
    let x = I::point(R::fraction(27, 8).unwrap());
    assert_eq!(
        x.pow_rational(&1.into(), &3.into(), i32::MIN, &mut budget())
            .unwrap()
            .range
            .components(),
        &[E::from_finite(d(3, 3, -1))]
    );
    let large = rug::Integer::from(1) << 1024u32;
    for (a, b) in [
        (large.clone() + 1, large.clone() - 1),
        (large.clone() - 1, large + 1),
    ] {
        let q = Q::from((a, b));
        let x = I::point(q.to_string().parse::<R>().unwrap());
        let image = x
            .pow_rational(&1.into(), &7.into(), -64, &mut budget())
            .unwrap();
        oracle::verify(Ok(image.clone()), &Some((V(q.clone()), V(q))), 1, 7, -64);
        assert_eq!(
            x.pow_rational(
                &1.into(),
                &7.into(),
                -64,
                &mut DyadicBudget::new(32768, 10000)
            ),
            Err(IntervalError::WorkExhausted)
        );
        assert_eq!(
            x.pow_rational(&1.into(), &7.into(), -64, &mut budget())
                .unwrap(),
            image
        );
    }
}

/// Send the closed reciprocal cube-root rays to a fresh process and check the inverse cube on both rays.
#[cfg(feature = "serde")]
#[test]
fn exact_replay_then_further_power_in_fresh_process() {
    /// Exact child test filter bound to the payload receipt.
    const CASE: &str = "exact_replay_then_further_power_in_fresh_process";
    /// Environment key carrying the serialized parent set.
    const ENV: &str = "HYPERINTERVAL_POWER_REPLAY";
    if let Ok(bytes) = std::env::var(ENV) {
        let set: IntervalSet2<DyadicInterval> = serde_json::from_str(&bytes).unwrap();
        assert_eq!(serde_json::to_string(&set).unwrap(), bytes);
        assert!(!set.contains_point(&0.into(), 0, &mut budget()).unwrap());
        // x^(-1/3) on [-8,8] has the two rays ending at -1/2 and +1/2.
        let rays = [
            E::below(d(-1, -1, -1)).unwrap(),
            E::above(d(1, 1, -1)).unwrap(),
        ];
        assert!(set.components() == rays);
        for (piece, expected) in set.components().iter().zip([d(-8, 0, 0), d(0, 8, 0)]) {
            let result = piece
                .pow_rational(&(-3).into(), &1.into(), -32, &mut budget())
                .unwrap();
            assert_eq!(result.domain, DomainCoverage::Complete);
            assert_eq!(result.range.components().len(), 1);
            assert_eq!(result.range.components()[0].as_finite(), Some(&expected));
        }
        replay_binary::confirm(CASE, &bytes);
        return;
    }
    let image = d(-8, 8, 0)
        .pow_rational(&(-1).into(), &3.into(), -64, &mut budget())
        .unwrap();
    assert_eq!(image.domain, DomainCoverage::Partial);
    let bytes = serde_json::to_string(&image.range).unwrap();
    replay_binary::run(CASE, ENV, &bytes);
}

/// Validate the denominator even for empty sources, then consume the empty set and check rounding of one.
#[cfg(feature = "rational")]
#[test]
fn rational_empty_and_zero_power_keep_domain_validation_and_compose() {
    use hyperinterval::RationalInterval;
    use hyperreal::Rational;

    let empty = RationalInterval::empty();
    for (n, q) in [(1, 3), (-1, 3), (0, 7)] {
        let mut no_work = DyadicBudget::new(0, 0);
        let result = empty
            .pow_rational(&n.into(), &q.into(), i32::MIN, &mut no_work)
            .unwrap();
        assert!(result.range.is_empty());
        assert_eq!(result.domain, DomainCoverage::Complete);
        assert_eq!(result.range.exp(i32::MIN, &mut no_work).unwrap(), result);
        assert_eq!(no_work.remaining_work(), 0);
    }
    for n in [0, 1, -1] {
        assert_eq!(
            empty.pow_rational(&n.into(), &0.into(), i32::MIN, &mut DyadicBudget::new(0, 0)),
            Err(IntervalError::ContainsZero)
        );
    }
    let source = RationalInterval::new(
        Rational::fraction(-2, 3).unwrap(),
        Rational::fraction(5, 7).unwrap(),
    )
    .unwrap();
    for (precision, expected) in [(-16, d(1, 1, 0)), (4, d(0, 1, 4))] {
        let result = source
            .pow_rational(&0.into(), &7.into(), precision, &mut budget())
            .unwrap();
        assert_eq!(result.domain, DomainCoverage::Complete);
        assert_eq!(result.range.components(), &[E::from_finite(expected)]);
    }
}

/// A successful zero-test harness or a receipt for different bytes cannot qualify a replay.
#[cfg(feature = "serde")]
#[test]
fn replay_requires_evidence_from_the_payload_consumer() {
    let case = "exact_replay_then_further_power_in_fresh_process";
    for transcript in [
        String::new(),
        "test result: ok. 0 passed; 0 failed;".to_owned(),
        format!("HYPERINTERVAL_REPLAYED {case} [1]"),
        "HYPERINTERVAL_REPLAYED other_case [2]".to_owned(),
    ] {
        assert!(!replay_binary::confirmed(&transcript, case, "[2]"));
    }
    let receipt = format!("HYPERINTERVAL_REPLAYED {case} [2]");
    for transcript in [receipt.clone(), format!("test {case} ... {receipt}\nok")] {
        assert!(replay_binary::confirmed(&transcript, case, "[2]"));
    }
}

/// Transport each serialized input to a child that must confirm it after all checks.
#[cfg(feature = "serde")]
#[path = "support/replay_binary.rs"]
mod replay_binary;

/// Use the same selector as the six-word fractional-power fuzz target.
#[path = "support/power_source.rs"]
mod power_source;

/// Exercise the entire selector word. Using the same digit for both decisions
/// previously confined all finite dyadic intervals to the unit grid.
#[test]
fn every_power_source_shape_reaches_every_signed_scale() {
    let mut seen = [[false; 9]; 5];
    for word in i16::MIN..=i16::MAX {
        let (scale, shape) = power_source::scale_and_shape(word);
        assert!((-4..=4).contains(&scale));
        seen[usize::from(shape)][(scale + 4) as usize] = true;
    }
    assert_eq!(seen, [[true; 9]; 5]);
}

/// A closed MPFR bracket around a cube root can include one even when
/// the exact root differs. Exercise both signs and reciprocal powers.
#[cfg(not(target_env = "msvc"))]
#[test]
fn singleton_power_requires_the_exact_reduced_equation() {
    let epsilon = oracle::q(&1, -5000);
    for sign in [-1, 1] {
        let unit = IntervalSet2::from_interval(E::from_finite(d(sign, sign, 0)));
        let exact = rug::Rational::from(sign);
        for n in [-2, 2] {
            assert!(oracle::encloses_power(&unit, &exact, n, 6));
            for neighbor in [exact.clone() - &epsilon, exact.clone() + &epsilon] {
                assert!(!oracle::encloses_power(&unit, &neighbor, n, 6));
            }
        }
    }
}

/// Normalizing the sign of i32::MIN divided by −1 gives the positive
/// exponent 2^31. Its magnitude fits u32 and both signed units map to one.
#[cfg(not(target_env = "msvc"))]
#[test]
fn denominator_sign_must_not_overflow_the_reduced_oracle_numerator() {
    use oracle::End::Value;
    for base in [-1, 1] {
        let input = d(base, base, 0);
        let result = input
            .pow_rational(&i32::MIN.into(), &(-1).into(), -8, &mut budget())
            .unwrap();
        assert_eq!(result.domain, DomainCoverage::Complete);
        assert_eq!(result.range.components(), &[E::from_finite(d(1, 1, 0))]);
        let end = Value(base.into());
        oracle::verify(Ok(result), &Some((end.clone(), end)), i32::MIN, -1, -8);
    }
}
