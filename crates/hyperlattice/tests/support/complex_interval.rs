//! Directed interval arithmetic for the complex series and ODE references.
//!
//! Native bounds enter as exact rationals. The formulas need outward
//! rounding, but acceptance must compare the original endpoints. Rounding
//! two disjoint intervals toward each other can create a spurious overlap.
//! These finite fixtures fit MPFR's exponent range. Neither input refinement
//! nor GMP allocation has an independent work or memory budget here.

use hyperlattice::{Rational, Real};
use rug::{Float, Rational as Mpq, float::Round};

/// Transfer signed numerator and denominator magnitudes without floating conversion.
#[path = "../../../hyperinterval/tests/support/rational_oracle.rs"]
mod rational_oracle;
use rational_oracle::mpq;

/// Working precision in bits for both independent formulas.
pub(super) const PRECISION: u32 = 768;

/// Closed interval for one component. Arithmetic assumes ordered finite
/// endpoints. Reusing an operand does not track correlations.
#[derive(Clone)]
pub(crate) struct Interval {
    /// Inclusive lower bound.
    pub(super) lo: Float,
    /// Inclusive upper bound.
    pub(super) hi: Float,
}

impl Interval {
    /// Represent a small integer exactly at both endpoints.
    pub(super) fn integer(value: i32) -> Self {
        Self {
            lo: Float::with_val(PRECISION, value),
            hi: Float::with_val(PRECISION, value),
        }
    }

    /// Round an ordered rational interval outward for arithmetic or width bounds.
    fn outward(lo: &Mpq, hi: &Mpq) -> Self {
        Self {
            lo: Float::with_val_round(PRECISION, lo, Round::Down).0,
            hi: Float::with_val_round(PRECISION, hi, Round::Up).0,
        }
    }

    /// Require an ordered native enclosure at −850 before outward conversion.
    /// Unavailable or reversed input bounds fail the fixture.
    pub(super) fn native(value: &Real) -> Self {
        Self::from_bounds(&value.certified_rational_interval(-850).unwrap())
    }

    /// Preserve rational fixture bounds exactly until the final directed
    /// conversion. Reversed inputs are an error even below MPFR resolution.
    pub(super) fn from_bounds(bounds: &[Rational; 2]) -> Self {
        let [lo, hi] = bounds.each_ref().map(mpq);
        assert!(lo <= hi);
        Self::outward(&lo, &hi)
    }

    /// Require finite ordered endpoints and a strict upper bound on width.
    /// Borrow the endpoints until MPFR performs the directed subtraction.
    fn narrow(&self, limit: &Float) -> bool {
        self.lo.is_finite()
            && self.hi.is_finite()
            && self.lo <= self.hi
            && Float::with_val_round(PRECISION, &self.hi - &self.lo, Round::Up).0 < *limit
    }

    /// Check closed overlap against exact native endpoints. A shared endpoint
    /// counts. Reject reversed pairs even if they round to the same value.
    ///
    /// Both widths must round upward below 2^-bits. The outward native
    /// conversion can conservatively exclude a width just below that limit.
    /// Passing demonstrates consistency at this resolution, not exact equality.
    pub(crate) fn agrees_with(&self, native: &[Rational; 2], bits: u32) -> bool {
        let limit = Float::with_val(PRECISION, 1) >> bits;
        let [lo, hi] = native.each_ref().map(mpq);
        lo <= hi
            && self.narrow(&limit)
            && self.lo <= hi
            && self.hi >= lo
            && Self::outward(&lo, &hi).narrow(&limit)
    }

    /// Add corresponding borrowed endpoints with Down/Up rounding, enclosing the sum of valid finite intervals.
    pub(super) fn add(&self, other: &Self) -> Self {
        Self {
            lo: Float::with_val_round(PRECISION, &self.lo + &other.lo, Round::Down).0,
            hi: Float::with_val_round(PRECISION, &self.hi + &other.hi, Round::Up).0,
        }
    }

    /// Negate and swap endpoints exactly, reversing their order without magnitude rounding.
    pub(super) fn neg(&self) -> Self {
        Self {
            lo: -self.hi.clone(),
            hi: -self.lo.clone(),
        }
    }

    /// Enclose all four endpoint products with directed rounding and select the lower minimum and upper maximum.
    ///
    /// An exact zero operand short-circuits products. Assumes valid finite intervals;
    /// repeated operands retain no correlation and are not a specialized interval square.
    pub(super) fn mul(&self, other: &Self) -> Self {
        if (self.lo == 0 && self.hi == 0) || (other.lo == 0 && other.hi == 0) {
            return Self::integer(0);
        }
        let pairs = [
            (&self.lo, &other.lo),
            (&self.lo, &other.hi),
            (&self.hi, &other.lo),
            (&self.hi, &other.hi),
        ];
        let lo = pairs
            .iter()
            .map(|(a, b)| Float::with_val_round(PRECISION, *a * *b, Round::Down).0)
            .reduce(|a, b| if a < b { a } else { b })
            .unwrap();
        let hi = pairs
            .iter()
            .map(|(a, b)| Float::with_val_round(PRECISION, *a * *b, Round::Up).0)
            .reduce(|a, b| if a > b { a } else { b })
            .unwrap();
        Self { lo, hi }
    }

    /// Divide outward by a positive recurrence index or odd series divisor.
    /// Reject zero and counts outside the u32 range before division.
    pub(super) fn div_count(&self, count: usize) -> Self {
        let count = u32::try_from(count).unwrap();
        assert_ne!(count, 0);
        Self {
            lo: Float::with_val_round(PRECISION, &self.lo / count, Round::Down).0,
            hi: Float::with_val_round(PRECISION, &self.hi / count, Round::Up).0,
        }
    }

    /// Return max(abs(lo),abs(hi)); for valid finite endpoints this bounds magnitude without further arithmetic rounding.
    pub(super) fn magnitude(&self) -> Float {
        let lo = self.lo.clone().abs();
        let hi = self.hi.clone().abs();
        if lo > hi { lo } else { hi }
    }
}

/// Require one matching interval per component in a completed benchmark row.
/// The producer fixes component order and the native array fixes the arity.
pub(crate) fn components_agree<const N: usize>(
    reference: &[Interval],
    native: &[[Rational; 2]; N],
    bits: u32,
) -> bool {
    N != 0
        && reference.len() == N
        && reference
            .iter()
            .zip(native)
            .all(|(a, b)| a.agrees_with(b, bits))
}

/// A singleton strictly above one falls below the first MPFR step above one.
#[test]
fn oracle_rejects_gap_above() {
    crate::mpfr::cleanup_on_thread_exit();
    let x = Rational::one() + Rational::from(2).powi((-800).into()).unwrap();
    assert!(!Interval::integer(1).agrees_with(&[x.clone(), x], 200));
}

/// A singleton strictly below one cannot reach the point one either.
#[test]
fn oracle_rejects_gap_below() {
    crate::mpfr::cleanup_on_thread_exit();
    let x = Rational::one() - Rational::from(2).powi((-800).into()).unwrap();
    assert!(!Interval::integer(1).agrees_with(&[x.clone(), x], 200));
}

/// Conversion must not hide a reversed pair of rational endpoints.
#[test]
fn oracle_rejects_reversed_native() {
    crate::mpfr::cleanup_on_thread_exit();
    let x = Rational::one() + Rational::from(2).powi((-800).into()).unwrap();
    let reference = Interval::from_bounds(&[Rational::one(), x.clone()]);
    let reversed = [x, Rational::one()];
    assert!(!Interval::integer(1).agrees_with(&reversed, 200));
    assert!(!reference.agrees_with(&reversed, 200));
}

/// Exact contact passes even for negative improper fractions. A reversed
/// reference or an omitted or extra component must fail independently.
#[test]
fn closed_contact_requires_complete_ordered_components() {
    crate::mpfr::cleanup_on_thread_exit();
    let x = Rational::from(-2);
    let near = &x + Rational::fraction(1, 3).unwrap();
    let native = [[x, near.clone()], [near, Rational::from(-1)]];
    let ends = [Interval::integer(-2), Interval::integer(-1)];
    assert!(components_agree(&ends, &native, 0));
    assert!(!components_agree(&ends[..1], &native, 0));
    assert!(!components_agree(&ends, &[native[0].clone()], 0));
    let reversed = Interval {
        lo: Float::with_val(PRECISION, -1.75),
        hi: ends[0].hi.clone(),
    };
    assert!(!reversed.agrees_with(&native[0], 0));
}
