//! Differential and storage checks for the two integer sign enclosures.

use super::*;

/// Form an exact signed endpoint or coefficient with a nonzero denominator.
fn fraction(numerator: i64, denominator: i64) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// The Bernstein decision through the exact rational basis change.
fn reference(coefficients: &[Real], lower: &Real, upper: &Real) -> Option<RealSign> {
    univariate_unit_interval_strict_bernstein_sign(
        &polynomial_restrict_to_interval(coefficients, lower, upper).unwrap(),
        &CurveContext::STRICT,
    )
    .unwrap()
}

/// Interval Horner in exact `Real` arithmetic.
fn horner_reference(coefficients: &[Real], lower: &Real, upper: &Real) -> Option<RealSign> {
    let (leading, rest) = coefficients.split_last()?;
    let (mut low, mut high) = (leading.clone(), leading.clone());
    let strict = |left: &Real, right: &Real| {
        compare_reals(left, right, &CurveContext::STRICT).expect("exact rationals")
    };
    for coefficient in rest.iter().rev() {
        let products = [&low * lower, &low * upper, &high * lower, &high * upper];
        let mut minimum = products[0].clone();
        let mut maximum = products[0].clone();
        for product in &products[1..] {
            if strict(product, &minimum) == Ordering::Less {
                minimum = product.clone();
            }
            if strict(product, &maximum) == Ordering::Greater {
                maximum = product.clone();
            }
        }
        low = minimum + coefficient;
        high = maximum + coefficient;
    }
    if strict(&low, &Real::zero()) == Ordering::Greater {
        Some(RealSign::Positive)
    } else if strict(&high, &Real::zero()) == Ordering::Less {
        Some(RealSign::Negative)
    } else {
        None
    }
}

/// Compare the integer sign filter with rational basis conversion over varied brackets
/// and check nonrational fallback.
#[test]
fn integer_bernstein_sign_decides_as_the_rational_basis_change() {
    // Small rational polynomials, including zero and vanishing leading
    // coefficients, on wide, narrow, negative and root-containing
    // brackets with unrelated denominators.
    let brackets = [
        (fraction(-3, 2), fraction(5, 3)),
        (fraction(0, 1), fraction(1, 1)),
        (fraction(1, 3), fraction(1, 2)),
        (fraction(-7, 5), fraction(-1, 7)),
        (fraction(63, 64), fraction(127, 128)),
        (
            fraction(1_000_001, 1_000_000),
            fraction(1_000_003, 1_000_000),
        ),
    ];
    let mut decided = [0_usize; 2];
    let mut horner_decided = [0_usize; 2];
    for degree in 0..=7_i64 {
        for salt in 0..24_i64 {
            let coefficients: Vec<_> = (0..=degree)
                .map(|index| {
                    let numerator = ((index * 7 + salt * 5 + 3) % 13) - 6;
                    if (index + salt) % 5 == 0 {
                        Real::zero()
                    } else {
                        fraction(numerator, (index + salt) % 4 + 1)
                    }
                })
                .collect();
            let mut filter = BracketSign::new(&coefficients);
            assert!(filter.prepare().unwrap());
            for (lower, upper) in &brackets {
                let expected = reference(&coefficients, lower, upper);
                let bracket = IntegerBracket::new(lower, upper).unwrap();
                let actual = filter.bernstein_sign(&bracket).unwrap();
                assert_eq!(actual, expected, "{coefficients:?} on [{lower}, {upper}]");
                decided[usize::from(actual.is_some())] += 1;
                let horner = bracket.horner_sign(&filter.scaled).unwrap();
                assert_eq!(
                    filter
                        .on_interval(lower, upper, &CurveContext::STRICT)
                        .unwrap(),
                    horner.or(expected)
                );
                assert_eq!(
                    horner,
                    horner_reference(&coefficients, lower, upper),
                    "Horner {coefficients:?} on [{lower}, {upper}]"
                );
                horner_decided[usize::from(horner.is_some())] += 1;
            }
        }
    }
    // Both outcomes are exercised.
    assert!(decided[0] > 0 && decided[1] > 0, "{decided:?}");
    assert!(
        horner_decided[0] > 0 && horner_decided[1] > 0,
        "{horner_decided:?}"
    );
    // (x - 1/3)^2 + 2^-200 is positive near 1/3, but only a narrow bracket
    // separates it; the zero polynomial never has a strict sign.
    let tiny = Real::from(2_i8).powi_i64(-200).unwrap();
    let near_square = [&fraction(1, 9) + &tiny, fraction(-2, 3), Real::one()];
    let mut filter = BracketSign::new(&near_square);
    assert!(filter.prepare().unwrap());
    for (lower, upper) in [
        (fraction(0, 1), fraction(1, 1)),
        (fraction(1, 3) - &tiny, fraction(1, 3) + &tiny),
    ] {
        assert_eq!(
            filter
                .bernstein_sign(&IntegerBracket::new(&lower, &upper).unwrap())
                .unwrap(),
            reference(&near_square, &lower, &upper),
        );
    }
    let third = fraction(1, 3);
    assert_eq!(
        filter
            .bernstein_sign(&IntegerBracket::new(&third, &third).unwrap())
            .unwrap(),
        Some(RealSign::Positive)
    );
    let unit = IntegerBracket::new(&r!(0), &r!(1)).unwrap();
    let zeros = [r!(0), r!(0)];
    let mut zero = BracketSign::new(&zeros);
    assert!(zero.prepare().unwrap());
    assert_eq!(zero.bernstein_sign(&unit).unwrap(), None);
    assert_eq!(
        BracketSign::new(&[])
            .on_interval(&r!(0), &r!(1), &CurveContext::STRICT)
            .unwrap(),
        None
    );

    let root = Real::from(2_i8).sqrt().unwrap();
    let symbolic = [root.clone(), Real::one()];
    let mut mixed = BracketSign::new(&symbolic);
    assert!(!mixed.prepare().unwrap());
    assert!(IntegerBracket::new(&r!(0), &root).is_none());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        assert_eq!(
            mixed.on_interval(&r!(0), &r!(1), &policy).unwrap(),
            Some(RealSign::Positive)
        );
        assert_eq!(
            BracketSign::new(&[r!(1), r!(1)])
                .on_interval(&r!(0), &root, &policy)
                .unwrap(),
            Some(RealSign::Positive)
        );
    }
}

/// On `[0, 1]`, `4 − 6t + 6t²` has Horner bounds `[−2, 4]` but degree-two
/// Bernstein controls `[4, 1, 4]`. Elevation preserves positivity. Deny
/// each of the three retained 17-slot rows before any sign can escape.
#[test]
fn bracket_storage_cancellation_and_retry() {
    use crate::bezier_offset::{matching_rows, refuse_matching_row};
    use crate::storage::interrupt_workspace;
    use crate::test_support::{after_denial, strict_parameter};
    let root =
        BezierParameter2::Algebraic(strict_parameter(vec![r!(-1), r!(0), r!(2)], r!(0), r!(1)));
    let mut source = vec![r!(4), r!(-6), r!(6)];
    source.resize(17, Real::zero());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run = || signed_coefficients_at_parameter(&source, &root, &policy);
        let expected = Ok(Classification::Decided(RealSign::Positive));
        assert_eq!(run(), expected);
        for skip in 0..3 {
            assert_eq!(
                refuse_matching_row::<BigInt, _>(17, skip, run),
                Err(CurveError::StorageUnavailable)
            );
            let token = crate::CancellationToken::new();
            let report =
                work_budget::with_cancellable_budget(crate::WorkBudget::UNLIMITED, &token, || {
                    assert_eq!(
                        interrupt_workspace(17, skip, Some(token.clone()), run),
                        Err(CurveError::UncertainFiniteCurveProjection {
                            reason: UncertaintyReason::BudgetExhausted
                        })
                    );
                });
            assert_eq!(report.result.unwrap_err().kind(), WorkKind::Cancellation);
            assert_eq!(run(), expected);
        }
        let mut filter = BracketSign::new(&source);
        assert_eq!(
            matching_rows::<BigInt>(17, || {
                assert_eq!(
                    filter.at_parameter(&root, &policy).unwrap(),
                    Some(RealSign::Positive)
                );
            }),
            3
        );
        after_denial(|| {
            assert_eq!(
                filter.at_parameter(&root, &policy),
                Err(CurveError::UncertainFiniteCurveProjection {
                    reason: UncertaintyReason::BudgetExhausted
                })
            );
        });
        // Reversing the same bracket still needs the Bernstein proof.
        assert_eq!(
            matching_rows::<BigInt>(17, || {
                assert_eq!(
                    filter.on_interval(&r!(1), &r!(0), &policy).unwrap(),
                    Some(RealSign::Positive)
                );
            }),
            0
        );
        #[cfg(feature = "dispatch-trace")]
        {
            use hyperreal::dispatch_trace;
            dispatch_trace::reset();
            let sign = dispatch_trace::with_recording(run);
            let trace = dispatch_trace::take_trace();
            assert_eq!(sign, expected);
            assert_eq!(
                trace.path_count(
                    "hypercurve",
                    "algebraic-parameter-sign",
                    "retained-interval-sign"
                ),
                1
            );
            assert_eq!(
                trace.path_count(
                    "hypercurve",
                    "algebraic-parameter-sign",
                    "retained-singleton-query"
                ),
                0
            );
        }
    }
}

/// A root of 2t²−1 is above 181/256 but shares its eight-step bracket.
/// Only the second enclosure can certify 256t−181. Reusing the integer
/// coefficients cannot bypass the sixteenth charged split.
#[test]
fn coprime_bracket_reuse_and_midpoint() {
    use crate::test_support::decided_ok;
    use hypersolve::work_budget::{WorkBudget, with_budget};
    let unit = BezierParameterInterval::try_new(r!(0), r!(1)).unwrap();
    let defining = [r!(-1), r!(0), r!(2)];
    let mut coefficients = vec![r!(-181), r!(256)];
    coefficients.resize(17, Real::zero());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run = || coprime_filter_sign_by_bisection(&coefficients, &defining, &unit, &policy);
        let limit = |refinements| WorkBudget {
            refinements,
            promotions: usize::MAX,
        };
        let short = with_budget(limit(15), || {
            assert_eq!(
                run().unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(short.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(short.usage.refinements, 15);
        let full = with_budget(limit(16), || decided_ok(run()));
        assert_eq!(full.result.unwrap(), Some(RealSign::Positive));
        assert_eq!(full.usage.refinements, 16);
        let mid = with_budget(limit(1), || {
            decided_ok(coprime_filter_sign_by_bisection(
                &coefficients,
                &[r!(-1), r!(2)],
                &unit,
                &policy,
            ))
        });
        assert_eq!(mid.result.unwrap(), Some(RealSign::Negative));
        assert_eq!(mid.usage.refinements, 1);
    }
}

/// Check every homogeneous coefficient for A(1−t+t²⁷) with a
/// 63,500-bit positive integer A and endpoints straddling one.
/// Expand the three monomials independently by the binomial theorem.
#[test]
fn wide_bracket_bernstein_coefficients() {
    let a = (BigInt::one() << 63499usize) + 1_u8;
    let q = BigInt::one() << 2000usize;
    let p = &q - 1_u8;
    let r = &q + 1_u8;
    let endpoint = |v: &BigInt| {
        Real::new(HyperRational::from_bigint_fraction(v.clone(), q.magnitude().clone()).unwrap())
    };
    let bracket = IntegerBracket::new(&endpoint(&p), &endpoint(&r)).unwrap();
    let large = Real::new(HyperRational::from_bigint(a.clone()));
    let mut source = vec![Real::zero(); 28];
    source[0] = large.clone();
    source[1] = -&large;
    source[27] = large;
    let mut filter = BracketSign::new(&source);
    assert!(filter.prepare().unwrap());
    assert_eq!(
        filter.bernstein_sign(&bracket).unwrap(),
        Some(RealSign::Positive)
    );
    let choose = |n: u32, k| BigInt::from(num::integer::binomial(n, k));
    for k in 0..=27_u32 {
        let constant = choose(27, k) * q.pow(27);
        let low = if k < 27 {
            choose(26, k) * &p
        } else {
            BigInt::zero()
        };
        let high = if k > 0 {
            choose(26, k - 1) * &r
        } else {
            BigInt::zero()
        };
        let leading = choose(27, k) * p.pow(27 - k) * r.pow(k);
        assert_eq!(
            filter.value[k as usize],
            &a * (constant - (low + high) * q.pow(26) + leading)
        );
    }
}
