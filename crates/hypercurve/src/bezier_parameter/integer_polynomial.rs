//! Integer forms of ascending Bézier parameter polynomials.
//!
//! Bracket signs need one positive scale and all original degree slots.
//! Rational reconstruction also removes content to bound denominators
//! and to identify usable prime fields. Both paths borrow the scalar
//! coefficients and check row storage. Large integer limbs and the
//! arithmetic within a single step have no separate resource bound.

use super::*;
use crate::policy::{classify_with_work, decided_after_work};
use crate::storage::workspace;

/// Multiply by a known positive multiple of the canonical denominator.
/// Keeping the common content avoids a second normalization of a sign test.
pub(super) fn scaled_integer(value: &HyperRational, scale: &BigUint) -> BigInt {
    let magnitude = BigInt::from(value.numerator() * (scale / value.denominator()));
    if value.is_negative() {
        -magnitude
    } else {
        magnitude
    }
}

/// Multiply every coefficient by the least common positive denominator.
/// Preserve zero slots and common integer factors. A coefficient without
/// a stored rational representation declines before reserving a row.
/// The caller checks shared work on entry and before publishing a result.
pub(super) fn scaled_coefficients(coefficients: &[Real]) -> Classification<Option<Vec<BigInt>>> {
    // Check eligibility before building a potentially large scale for
    // a rational prefix followed by a symbolic coefficient.
    if coefficients
        .iter()
        .any(|c| c.exact_rational_ref().is_none())
    {
        return Classification::Decided(None);
    }
    let rationals = coefficients
        .iter()
        .map(|c| c.exact_rational_ref().expect("verified rational row"));
    let mut common = BigUint::one();
    for value in rationals.clone() {
        decided!(decided_after_work(()));
        if !value.denominator().is_one() && value.denominator() != &common {
            common = common.lcm(value.denominator());
        }
    }
    let mut row = decided!(workspace(coefficients.len()));
    for value in rationals {
        decided!(decided_after_work(()));
        row.push(scaled_integer(value, &common));
    }
    Classification::Decided(Some(row))
}

/// The magnitude of the primitive leading coefficient bounds every
/// reduced rational-root denominator. A surviving bound alone cannot
/// certify a root. A rootless reduction proves absence, whereas a
/// nonrational coefficient only declines this search. Neither needs
/// reconstruction. A refused row or cancelled search must propagate
/// to the caller before it can cache a completed miss.
pub(super) fn rational_root_denominator_bound(
    polynomial: &BezierParameterPolynomial,
) -> Classification<Option<BigUint>> {
    classify_with_work(|| {
        let Some(mut row) = decided!(scaled_coefficients(polynomial.coefficients())) else {
            return Classification::Decided(None);
        };
        if row.last().is_none_or(Zero::is_zero) {
            return Classification::Decided(None);
        }
        let mut content = BigUint::zero();
        for coefficient in &row {
            decided!(decided_after_work(()));
            content = content.gcd(coefficient.magnitude());
            if content.is_one() {
                break;
            }
        }
        if !content.is_one() {
            // The nonzero lead guarantees a positive divisor.
            let divisor = BigInt::from(content);
            for coefficient in &mut row {
                decided!(decided_after_work(()));
                *coefficient /= &divisor;
            }
        }
        if !decided!(could_have_rational_root_modulo_small_primes(&row)) {
            return Classification::Decided(None);
        }
        Classification::Decided(Some(row.pop().expect("nonempty polynomial").into_parts().1))
    })
}

/// Rejects rational roots by reduction modulo primes not dividing the lead.
///
/// A reduced rational root `a/b` of a primitive integer polynomial has
/// `b` dividing the leading coefficient. For a prime that does not divide
/// that coefficient, `b` is invertible in the finite field, so `a/b` must
/// appear as a root of the reduced polynomial. One rootless reduction is
/// therefore a complete exact rejection. Surviving every trial leaves reconstruction
/// open. Reuse a single residue row. Refusal or cancellation blocks
/// the search even if every prime would have been skipped.
fn could_have_rational_root_modulo_small_primes(coefficients: &[BigInt]) -> Classification<bool> {
    /// Trial prime fields for the rootless-reduction filter.
    const PRIMES: [u32; 11] = [2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31];
    let leading = coefficients
        .last()
        .expect("nonempty polynomial has a leading coefficient");
    let mut residues = decided!(workspace(coefficients.len()));
    for prime in PRIMES {
        decided!(decided_after_work(()));
        let leading_residue = bigint_modulo_u32(leading, prime);
        if leading_residue == 0 {
            continue;
        }
        residues.clear();
        residues.extend(
            coefficients
                .iter()
                .map(|coefficient| bigint_modulo_u32(coefficient, prime)),
        );
        let has_root = (0..prime).any(|candidate| {
            residues.iter().rev().fold(0_u64, |value, coefficient| {
                (value * u64::from(candidate) + u64::from(*coefficient)) % u64::from(prime)
            }) == 0
        });
        if !has_root {
            return Classification::Decided(false);
        }
    }
    Classification::Decided(true)
}

/// Folds base-2³² limbs modulo a nonzero modulus and returns the least
/// nonnegative residue, accounting for the sign of the original integer.
fn bigint_modulo_u32(value: &BigInt, modulus: u32) -> u32 {
    debug_assert_ne!(modulus, 0);
    let modulus = u64::from(modulus);
    let radix = (u64::from(u32::MAX) + 1) % modulus;
    let magnitude_residue = value.iter_u32_digits().rev().fold(0_u64, |residue, digit| {
        (residue * radix + u64::from(digit) % modulus) % modulus
    });
    if value.sign() == num::bigint::Sign::Minus && magnitude_residue != 0 {
        (modulus - magnitude_residue) as u32
    } else {
        magnitude_residue as u32
    }
}

#[cfg(test)]
mod tests {
    //! Compare the sieve and its consumers with independent rational witnesses.
    use super::*;

    /// Compare small-modulus arithmetic with floor remainders for signed values including a
    /// 200-bit input.
    #[test]
    fn native_small_modulus_matches_bigint_floor_remainder() {
        let wide = (BigInt::one() << 200_usize) + BigInt::from(123_456_789_u64);
        let values = [
            BigInt::zero(),
            BigInt::from(1_i8),
            BigInt::from(-1_i8),
            BigInt::from(i128::MAX),
            BigInt::from(i128::MIN),
            wide.clone(),
            -wide,
        ];
        for prime in [2_u32, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31] {
            let modulus = BigInt::from(prime);
            for value in &values {
                assert_eq!(
                    bigint_modulo_u32(value, prime),
                    value
                        .mod_floor(&modulus)
                        .to_u32()
                        .expect("small-prime residue fits u32")
                );
            }
        }
    }

    /// `(3t − 1)(1 + t¹⁵)` has exactly one root in `[0, 1]`. Refuse
    /// each 17-slot sieve row on a fresh selection. Neither a witness
    /// nor a completed miss may be shared until a successful retry.
    #[test]
    fn rational_sieve_storage_and_retry() {
        use crate::bezier_offset::refuse_matching_row;
        use crate::storage::interrupt_workspace;
        use crate::test_support::strict_parameter;
        let mut coefficients = vec![r!(0); 17];
        for index in [0, 15] {
            coefficients[index] = r!(-1);
            coefficients[index + 1] = r!(3);
        }
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let root = strict_parameter(coefficients.clone(), r!(0), r!(1));
            let clone = root.clone();
            let check_cold = || {
                assert_eq!(clone.scalar(), None);
                assert!(
                    !clone
                        .data
                        .shared
                        .point_reconstruction_exhausted
                        .load(AtomicOrdering::Relaxed)
                );
            };
            let query = || root.represented_exact_point();
            for result in [
                refuse_matching_row::<BigInt, _>(17, 0, query),
                refuse_matching_row::<u32, _>(17, 0, query),
            ] {
                assert!(
                    matches!(result, Err(crate::ExactCurveError::Blocked(reason)) if reason.reason() == UncertaintyReason::StorageUnavailable)
                );
                check_cold();
            }
            for skip in 0..2 {
                let token = crate::CancellationToken::new();
                let report = work_budget::with_cancellable_budget(
                    crate::WorkBudget::UNLIMITED,
                    &token,
                    || {
                        assert_eq!(
                            interrupt_workspace(17, skip, Some(token.clone()), || root
                                .represented_exact_point_with_policy(&policy)),
                            Ok(Classification::Uncertain(
                                UncertaintyReason::BudgetExhausted
                            ))
                        );
                    },
                );
                assert_eq!(report.result.unwrap_err().kind(), WorkKind::Cancellation);
                check_cold();
            }
            assert_eq!(
                root.represented_exact_point_with_policy(&policy),
                Ok(Classification::Decided(Some(r!(1 / 3))))
            );
            assert_eq!(clone.scalar(), Some(&r!(1 / 3)));
            assert_eq!(query().unwrap(), Some(r!(1 / 3)));
        }
    }

    /// Discover a symbolic coefficient before building even the first
    /// single-word scale. In particular a long rational prefix should
    /// never force a large common denominator for a declined row.
    #[test]
    fn rational_sieve_declines_before_scaling() {
        use crate::bezier_offset::matching_rows;
        for row in [
            [Real::pi(), r!(1 / 3), r!(2 / 5)],
            [r!(1 / 3), r!(2 / 5), Real::pi()],
        ] {
            assert_eq!(
                matching_rows::<usize>(1, || {
                    assert_eq!(scaled_coefficients(&row), Classification::Decided(None));
                }),
                0
            );
        }
    }

    /// The primitive lead of 5(1 − A t²)/7 is −A. Every trial
    /// prime divides A, so the sieve must allow reconstruction.
    /// The positive root is irrational because A is square-free.
    #[test]
    fn rational_sieve_skipped_primes_do_not_certify_a_root() {
        use crate::test_support::{decided, strict_parameter};
        let a = 200_560_490_130_i64; // Product of the primes through 31.
        let leading = (Real::from(-5 * a) / r!(7)).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let root = strict_parameter(vec![r!(5 / 7), r!(0), leading.clone()], r!(0), r!(1));
            let polynomial = root.polynomial();
            assert_eq!(
                decided(rational_root_denominator_bound(polynomial)),
                Some(BigUint::from(a as u64))
            );
            assert_eq!(
                polynomial.square_free_rational_root_in_interval(root.interval(), &policy),
                Ok(Classification::Decided(None))
            );
            assert_eq!(root.scalar(), None);
        }
    }

    /// A denied sieve row stops Sturm isolation before it can retain
    /// an algebraic substitute for a discoverable rational root.
    #[test]
    fn rational_sieve_refusal_stops_root_isolation() {
        use crate::storage::refuse_workspace_for;
        let polynomial =
            BezierParameterPolynomial::try_new_power_basis(vec![r!(-1), r!(3), r!(-1), r!(3)])
                .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let isolate = || polynomial.isolate_unit_interval_roots_with_policy(&policy);
            for denied in [
                refuse_workspace_for::<BigInt, _>(4, isolate),
                refuse_workspace_for::<u32, _>(4, isolate),
            ] {
                assert!(matches!(
                    denied,
                    Ok(Classification::Uncertain(
                        UncertaintyReason::StorageUnavailable
                    ))
                ));
            }
            let roots = crate::test_support::decided_ok(isolate());
            assert!(matches!(roots.as_slice(), [BezierParameter2::Exact(t)] if t == &r!(1/3)));
        }
    }

    /// A rational midpoint uses one attempt. A rootless reduction or an
    /// already narrow isolator needs none. An enclosing refusal still
    /// blocks each result, including a decline on symbolic coefficients.
    #[test]
    fn rational_sieve_midpoint_and_zero_work() {
        use crate::test_support::after_denial;
        use hypersolve::work_budget::{WorkBudget, with_budget};
        let unit = BezierParameterInterval::try_new(r!(0), r!(1)).unwrap();
        let narrow = BezierParameterInterval::try_new(r!(5 / 16), r!(11 / 32)).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (source, interval, expected, refinements) in [
                (
                    vec![r!(-1), r!(2), r!(-1), r!(2)],
                    &unit,
                    Some(r!(1 / 2)),
                    1,
                ),
                (vec![r!(-1), r!(0), r!(2)], &unit, None, 0),
                (
                    vec![r!(-5 / 7), r!(15 / 7), r!(-5 / 7), r!(15 / 7)],
                    &narrow,
                    Some(r!(1 / 3)),
                    0,
                ),
                (vec![-Real::pi(), Real::pi(), r!(1)], &unit, None, 0),
            ] {
                let polynomial = BezierParameterPolynomial::try_new_power_basis(source).unwrap();
                let query = || polynomial.square_free_rational_root_in_interval(interval, &policy);
                after_denial(|| {
                    assert_eq!(
                        query(),
                        Ok(Classification::Uncertain(
                            UncertaintyReason::BudgetExhausted
                        ))
                    )
                });
                let report = with_budget(
                    WorkBudget {
                        refinements,
                        promotions: 0,
                    },
                    query,
                );
                assert_eq!(report.usage.refinements, refinements);
                assert_eq!(
                    report.result.unwrap(),
                    Ok(Classification::Decided(expected))
                );
            }
        }
    }
}
