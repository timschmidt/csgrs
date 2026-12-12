//! Exact rational operations admitted before Hyperreal normalization or arithmetic.
use crate::{DyadicBudget, IntervalError, RationalInterval};
use core::cmp::Ordering;
use hyperreal::Rational;

/// Reserve pending canonical reductions in operand order before reading either
/// canonical fraction. A second refusal leaves any successful first debit in place.
pub(crate) fn reserve_reductions(
    left: &Rational,
    right: &Rational,
    budget: &mut DyadicBudget,
) -> Result<(), IntervalError> {
    for source in [left, right] {
        reserve_reduction(source, budget)?;
    }
    Ok(())
}

/// Charge three quadratic stages at the stored part width for a potentially
/// unreduced fraction. Canonical storage requires zero work here. The reservation
/// is independent of any separately cached canonical value.
pub(crate) fn reserve_reduction(
    source: &Rational,
    budget: &mut DyadicBudget,
) -> Result<(), IntervalError> {
    let bits = source.reduction_input_bits();
    if bits != 0 {
        budget.reserve(bits, 3, true)?;
    }
    Ok(())
}

/// A borrowed admission view sharing a native arithmetic counter.
///
/// Mathematical operations delegate to Hyperreal without changing its dispatch
/// order. Admission inspects stored, possibly unreduced ratio parts without
/// canonicalization. Let `s(x)` be the larger stored numerator/denominator bit
/// count. Comparison/multiplication reserve `n=s(a)+s(b)` coefficient bits;
/// addition/subtraction reserve one more carry bit. Comparison costs `4*n²`
/// units and arithmetic costs `16*n²`, with n clamped to one for charging.
/// Charges precede all delegated arithmetic and do not depend on cache warmth.
/// A width above the caller's limit returns [`IntervalError::SizeExhausted`].
/// If the width fits but the charge overflows or exceeds the remaining work,
/// the operation returns [`IntervalError::WorkExhausted`]. Either refusal
/// leaves the shared counter available for a cheaper operation.
///
/// These are deterministic admission weights and input/result coefficient
/// envelopes, not a count of Hyperreal's GCD steps, CPU instructions, internal
/// temporary space or retained caches. Payload lifecycle, input construction and
/// cache work retain their existing exclusions. This view does not establish a
/// whole-work or total-heap bound for rational arithmetic.
#[derive(Debug)]
pub struct RationalArithmetic<'a> {
    /// Caller-owned bit ceiling and remaining work shared with subsequent conversions.
    budget: &'a mut DyadicBudget,
}

impl DyadicBudget {
    /// Borrow exact rational admission using this same remaining counter.
    /// No fresh budget is created; subsequent dyadic conversion/arithmetic shares it.
    pub fn rational(&mut self) -> RationalArithmetic<'_> {
        RationalArithmetic { budget: self }
    }
}

impl RationalArithmetic<'_> {
    /// Reserve quadratic stages at the combined raw operand width, including an optional carry bit.
    fn admit(
        &mut self,
        left: &Rational,
        right: &Rational,
        carry: bool,
        stages: u64,
    ) -> Result<(), IntervalError> {
        let size = |value: &Rational| {
            let (_, numerator, denominator) = value.ratio_parts();
            numerator.bits().max(denominator.bits())
        };
        let bits = size(left)
            .saturating_add(size(right))
            .saturating_add(u64::from(carry));
        self.budget.reserve(bits, stages, true)
    }

    /// Exact total comparison after admission, with no rounded intermediate.
    pub fn compare(
        &mut self,
        left: &Rational,
        right: &Rational,
    ) -> Result<Ordering, IntervalError> {
        self.admit(left, right, false, 4)?;
        Ok(left
            .partial_cmp(right)
            .expect("finite rational total order"))
    }

    /// Exact sum through Hyperreal's existing arithmetic authority.
    pub fn add(&mut self, left: &Rational, right: &Rational) -> Result<Rational, IntervalError> {
        self.admit(left, right, true, 16)?;
        Ok(left + right)
    }

    /// Exact difference through Hyperreal's existing arithmetic authority.
    pub fn sub(&mut self, left: &Rational, right: &Rational) -> Result<Rational, IntervalError> {
        self.admit(left, right, true, 16)?;
        Ok(left - right)
    }

    /// Exact product through Hyperreal's existing arithmetic authority.
    pub fn mul(&mut self, left: &Rational, right: &Rational) -> Result<Rational, IntervalError> {
        self.admit(left, right, false, 16)?;
        Ok(left * right)
    }

    /// Construct an exact closed interval after one admitted endpoint comparison.
    /// Equal endpoints form a singleton. If the lower endpoint exceeds the
    /// upper endpoint, the comparison stays charged and the result is
    /// [`IntervalError::ReversedEndpoints`]. A size or work refusal precedes
    /// the order check and preserves the remaining work.
    ///
    /// ```
    /// use hyperinterval::{DyadicBudget, IntervalError};
    /// use hyperreal::Rational;
    ///
    /// let half = Rational::fraction(1, 2).unwrap();
    /// let three_halves = Rational::fraction(3, 2).unwrap();
    /// // Each fraction has stored width two, so comparing costs 4 × (2 + 2)².
    /// let mut short = DyadicBudget::new(4, 63);
    /// assert_eq!(short.rational().interval(three_halves.clone(), half.clone()),
    ///            Err(IntervalError::WorkExhausted));
    /// assert_eq!(short.remaining_work(), 63);
    /// let mut work = DyadicBudget::new(4, 128);
    /// assert_eq!(work.rational().interval(three_halves.clone(), half.clone()),
    ///            Err(IntervalError::ReversedEndpoints));
    /// assert_eq!(work.remaining_work(), 64);
    /// let range = work.rational().interval(half.clone(), three_halves.clone()).unwrap();
    /// assert_eq!(range.bounds(), Some((&half, &three_halves)));
    /// assert_eq!(work.remaining_work(), 0);
    /// ```
    pub fn interval(
        &mut self,
        lower: Rational,
        upper: Rational,
    ) -> Result<RationalInterval, IntervalError> {
        if self.compare(&lower, &upper)? == Ordering::Greater {
            return Err(IntervalError::ReversedEndpoints);
        }
        Ok(RationalInterval::ordered(lower, upper))
    }
}

/// Charge two linear coefficient copies before any necessary canonical reduction
/// for a monotone endpoint evaluation. A later refusal retains the copy debit.
pub(crate) fn reserve_monotone_source(
    x: &Rational,
    budget: &mut DyadicBudget,
) -> Result<(), IntervalError> {
    let (_, n, d) = x.ratio_parts();
    budget.reserve(n.bits().max(d.bits()), 2, false)?;
    let width = x.reduction_input_bits();
    if width != 0 {
        budget.reserve(width, 3, true)?;
    }
    Ok(())
}

/// Decide whether a monotone operation can reuse its first endpoint image.
/// Shared live storage proves equality and differing signs prove inequality.
/// Word-sized inputs need no wide arithmetic reservation. For larger equal-sign
/// operands, charge linear work for comparing reduced parts, or quadratic work
/// for the possible cross-products of distinct unreduced encodings.
#[inline(never)]
pub(crate) fn same_monotone_source(
    first: &Rational,
    other: &Rational,
    budget: &mut DyadicBudget,
) -> Result<bool, IntervalError> {
    if first.storage_identity() == other.storage_identity() {
        return Ok(true);
    }
    let (ls, ln, ld) = first.ratio_parts();
    let (rs, rn, rd) = other.ratio_parts();
    if ls != rs {
        return Ok(false);
    }
    let width = ln.bits().max(ld.bits()).max(rn.bits()).max(rd.bits());
    if width > 64 {
        if first.reduction_input_bits() == 0 && other.reduction_input_bits() == 0 {
            budget.reserve(width, 2, false)?;
            return Ok(ln == rn && ld == rd);
        }
        let products = ln
            .bits()
            .saturating_add(rd.bits())
            .max(rn.bits().saturating_add(ld.bits()));
        budget.reserve(products, 2, true)?;
    }
    Ok(first == other)
}
