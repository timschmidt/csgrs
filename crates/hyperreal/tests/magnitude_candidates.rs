//! Failure, retry and exact reconstruction for the unsigned magnitude benchmarks.
//! The production selector has a separate admission policy.

use hyperreal::{Problem, Rational};
use num::BigUint;

/// A divisor is required even when there are no dividends. Check both batch
/// implementations against the same ordered pairs and reconstruct every input.
#[test]
fn division_checks_zero_before_empty_batches_and_retries() {
    let zero = BigUint::ZERO;
    let one = BigUint::from(1_u8);
    let d = (&one << 129_usize) + 23_u8;
    let q = (&one << 515_usize) - 1_u8;
    let r = &d - 1_u8;
    let inputs = [zero.clone(), r.clone(), &d * &q + &r, d.clone()];
    let expected = vec![
        (zero.clone(), zero.clone()),
        (zero.clone(), r.clone()),
        (q, r),
        (one.clone(), zero.clone()),
    ];
    for batch in [
        Rational::div_rem_magnitudes_barrett_batch_candidate,
        Rational::div_rem_magnitudes_backend_batch,
    ] {
        assert_eq!(batch(&[], &zero), Err(Problem::DivideByZero));
        assert_eq!(batch(&inputs, &zero), Err(Problem::DivideByZero));
        assert_eq!(batch(&[], &d), Ok(Vec::new()));
        assert_eq!(batch(&inputs, &d).unwrap(), expected);
        let identity = batch(&inputs, &one).unwrap();
        assert_eq!(identity.len(), inputs.len());
        for (input, pair) in inputs.iter().zip(identity) {
            assert_eq!(pair, (input.clone(), zero.clone()));
        }
    }
    for (input, pair) in inputs.iter().zip(expected) {
        assert_eq!(
            Rational::div_rem_magnitudes_barrett_candidate(input, &zero),
            Err(Problem::DivideByZero)
        );
        let (quotient, remainder) =
            Rational::div_rem_magnitudes_barrett_candidate(input, &d).unwrap();
        assert!(remainder < d);
        let product = Rational::multiply_magnitudes_ntt_candidate(&quotient, &d).unwrap();
        assert_eq!(&(product + &remainder), input);
        assert_eq!((quotient, remainder), pair);
    }
}

/// Squaring k full base-32768 digits makes the central coefficient
/// k times 32767². For k >= 2 it exceeds both moduli. Check the
/// complete carry chain against the expansion of (2^(15k) − 1)².
#[test]
fn transformed_products_lift_coefficients_and_propagate_carries() {
    let one = BigUint::from(1_u8);
    for digits in [1_usize, 2, 3, 15, 16, 17, 31, 32, 33, 256, 257] {
        let bits = 15 * digits;
        let value = (&one << bits) - 1_u8;
        let expected = (&one << (2 * bits)) - (&one << (bits + 1)) + 1_u8;
        assert_eq!(
            Rational::multiply_magnitudes_ntt_candidate(&value, &value),
            Ok(expected)
        );
    }
}

/// A failed division never enters candidate dispatch. Divisor one uses
/// the backend but the one-shot request still counts once. Neither
/// batch implementation emits a one-shot event.
#[cfg(feature = "dispatch-trace")]
#[test]
fn division_trace_distinguishes_requests_from_preparation() {
    use hyperreal::dispatch_trace::{reset, snapshot_trace, with_recording};
    let one = BigUint::from(1_u8);
    let zero = BigUint::ZERO;
    reset();
    let before = snapshot_trace();
    with_recording(|| {
        assert_eq!(
            Rational::div_rem_magnitudes_barrett_candidate(&one, &zero),
            Err(Problem::DivideByZero)
        );
        for batch in [
            Rational::div_rem_magnitudes_barrett_batch_candidate,
            Rational::div_rem_magnitudes_backend_batch,
        ] {
            assert_eq!(batch(&[], &zero), Err(Problem::DivideByZero));
            assert_eq!(batch(&[], &one), Ok(Vec::new()));
        }
    });
    assert_eq!(snapshot_trace(), before);
    let pair = with_recording(|| Rational::div_rem_magnitudes_barrett_candidate(&one, &one));
    assert_eq!(pair, Ok((one, zero)));
    assert_eq!(
        snapshot_trace().path_count(
            "rational_algorithm",
            "division-candidate",
            "block-wise-barrett"
        ),
        1
    );
}
