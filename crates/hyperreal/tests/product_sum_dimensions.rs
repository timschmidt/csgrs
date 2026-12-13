//! Product-sum shape admission must distinguish dimensions from numeric parsing.
//!
//! Empty and zero-valued operands still have dimensions. Equal-length cases span
//! the empty, singleton, fixed-width and generic accumulation paths and compare
//! with an independently specified rational sum. Retained three-term products
//! also exercise structural equality after reconstruction and native replay.

use hyperreal::{Problem, Rational, Real};

/// Reject every unequal pair of lengths zero through six before arithmetic.
///
/// All-zero inputs ensure an empty/zero identity cannot conceal a shape error.
/// The error's category and public text must describe dimensions, not parsing.
#[test]
fn unequal_product_sum_lengths_are_dimension_errors() {
    for left_len in 0..=6 {
        for right_len in 0..=6 {
            if left_len == right_len {
                continue;
            }
            let left = vec![Real::zero(); left_len];
            let right = vec![Real::zero(); right_len];
            let error = Real::sum_products(&left, &right).unwrap_err();
            assert_eq!(error, Problem::DimensionMismatch);
            assert_eq!(
                error.to_string(),
                "DimensionMismatch",
                "left={left_len}, right={right_len}"
            );
            assert_ne!(error, Problem::ParseError);
            assert!(std::error::Error::source(&error).is_none());
        }
    }
}

/// Preserve the exact sum 2/3 * sum(1..=n) = n(n+1)/3 for matching lengths.
///
/// Includes all short dispatch boundaries and a longer generic case. Consume the
/// result in a subsequent subtraction and require the original exact value again.
#[test]
fn matching_product_sum_lengths_preserve_exact_success() {
    for count in 0..=6_i64 {
        let left = (1..=count).map(Real::from).collect::<Vec<_>>();
        let right = vec![Real::new(Rational::fraction(2, 3).unwrap()); left.len()];
        let expected = Real::new(Rational::fraction(count * (count + 1), 3).unwrap());
        let result = Real::sum_products(&left, &right).unwrap();
        assert_eq!(result, expected);
        assert_eq!((&result + Real::one()) - Real::one(), expected);
    }
}

/// A rejected symbolic input shape must emit no scalar arithmetic/refinement work.
///
/// Input construction occurs outside the trace scope. Comparing the full snapshot
/// preserves both dispatch rows and rational counters, rather than one chosen path.
#[cfg(feature = "dispatch-trace")]
#[test]
fn dimension_rejection_precedes_scalar_dispatch() {
    use hyperreal::dispatch_trace::{reset, snapshot_trace, with_recording};

    let left = [Real::pi(), Real::e()];
    let right = [Real::one()];
    reset();
    let before = snapshot_trace();
    let result = with_recording(|| Real::sum_products(&left, &right));
    assert_eq!(result, Err(Problem::DimensionMismatch));
    assert_eq!(snapshot_trace(), before);
}

/// Independently constructed retained dot products have the same ordered definition.
/// Changing one weight or symbolic coefficient breaks that structural match.
/// JSON and CBOR replay must recover the original definition for subtraction.
#[test]
fn retained_dot_product_recognizes_independent_and_replayed_operands() {
    let coefficients = [Real::pi(), Real::e(), Real::from(2).sqrt().unwrap()];
    let weights = [Real::from(2), Real::from(-3), Real::from(5)];
    let dot = |c: &[Real; 3], w: &[Real; 3]| Real::active_dot3_refs(c.each_ref(), w.each_ref());
    let original = dot(&coefficients, &weights);
    let independent = dot(&coefficients, &weights);
    assert_eq!(original, independent);

    for i in 0..3 {
        let mut changed = weights.clone();
        changed[i] = &changed[i] + Real::one();
        assert_ne!(original, dot(&coefficients, &changed));
        let mut changed = coefficients.clone();
        changed[i] = Real::from(3).sqrt().unwrap();
        assert_ne!(original, dot(&changed, &weights));
    }

    #[cfg(feature = "serde")]
    for replay in [
        Real::from_json(&original.to_json()).unwrap(),
        Real::from_bytes(&original.to_bytes()).unwrap(),
    ] {
        assert_eq!(original, replay);
        assert_eq!(
            (&original - replay).exact_rational_normal_form(),
            Some(Rational::zero())
        );
    }
}
