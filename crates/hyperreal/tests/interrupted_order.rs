//! Public ordering decisions on stopped numerical samples and shared-node retries.
use hyperreal::{Computable, Rational};
use std::cmp::Ordering;
use std::sync::{Arc, atomic::AtomicBool};

/// exp(1/4) exceeds 1 + 1/4, so the represented result exceeds two.
fn positive_difference() -> Computable {
    Computable::rational(Rational::fraction(1, 4).unwrap())
        .exp()
        .multiply(Computable::rational(Rational::new(100)))
        .add(Computable::rational(Rational::new(-123)))
}

/// Either operand can own the asserted flag. A subsequent clean query uses the same graph.
#[test]
fn interruption_cannot_reverse_a_strict_order() {
    for reverse in [false, true] {
        for default in [false, true] {
            let value = positive_difference();
            let mut stopped = value.clone();
            stopped.abort(Arc::new(AtomicBool::new(true)));
            let one = Computable::one();
            let compare = |x: &Computable| {
                let (left, right) = if reverse { (&one, x) } else { (x, &one) };
                if default {
                    left.try_compare_to(right)
                } else {
                    left.try_compare_to_until(right, -64)
                }
            };
            let expected = if reverse {
                Ordering::Less
            } else {
                Ordering::Greater
            };
            let answer = compare(&stopped);
            assert!(
                answer.is_none() || answer == Some(expected),
                "reverse={reverse}, default={default}: {answer:?}"
            );
            assert_eq!(compare(&value), Some(expected));
        }
    }
}

/// A direct tolerance probe must also decline a direction when sampling is interrupted.
#[test]
fn tolerance_probe_never_reports_the_opposite_direction() {
    for reverse in [false, true] {
        let clean = positive_difference();
        let mut stopped = clean.clone();
        stopped.abort(Arc::new(AtomicBool::new(true)));
        let one = Computable::one();
        let probe = |x: &Computable| {
            if reverse {
                one.compare_absolute(x, -20)
            } else {
                x.compare_absolute(&one, -20)
            }
        };
        let expected = if reverse {
            Ordering::Less
        } else {
            Ordering::Greater
        };
        assert_ne!(probe(&stopped), expected.reverse());
        assert_eq!(probe(&clean), expected);
    }
}

/// A tolerance with no representable guard bit can still consume a structural proof.
#[test]
fn minimum_tolerance_preserves_proofs_and_declines_unrepresentable_sampling() {
    let one = Computable::one();
    assert_eq!(
        one.compare_absolute(&Computable::zero(), i32::MIN),
        Ordering::Greater
    );
    assert_eq!(
        positive_difference().try_compare_to_until(&one, i32::MIN),
        Some(Ordering::Greater)
    );
    assert_eq!(
        positive_difference().compare_absolute(&one, i32::MIN),
        Ordering::Equal
    );
}

/// A stopped root can reuse exact facts that require no numerical samples.
#[test]
fn stopped_exact_operands_still_order_by_proof() {
    let mut one = Computable::one();
    one.abort(Arc::new(AtomicBool::new(true)));
    assert_eq!(one.try_compare_to_until(&one, -64), Some(Ordering::Equal));
    assert_eq!(
        one.try_compare_to(&Computable::zero()),
        Some(Ordering::Greater)
    );
}

/// A stopped comparison in quantile admission must preserve its diagnostic.
#[test]
fn normal_quantile_propagates_interrupted_domain_comparison() {
    use hyperreal::{Problem, Real};
    // 1 < exp(1/4) < 4/3 places this probability strictly inside (1/2, 2/3).
    let probability =
        (Real::new(Rational::fraction(1, 4).unwrap()).exp().unwrap() / Real::from(2_i32)).unwrap();
    let mut stopped = probability.clone();
    stopped.abort(Arc::new(AtomicBool::new(true)));
    assert_eq!(stopped.qnorm(), Err(Problem::Cancelled));
    assert_eq!(
        probability
            .qnorm()
            .unwrap()
            .certified_sign_until(-64)
            .sign(),
        Some(hyperreal::RealSign::Positive)
    );
}
