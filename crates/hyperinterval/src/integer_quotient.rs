//! Tight neighboring integers for a signed i128 ratio, shared with fixed-point rounding.

use crate::IntervalError;

/// Return the floor and ceiling for a strictly positive denominator. At a signed
/// limit an integral quotient needs no correction, so both endpoints fit in i128.
#[inline]
pub(crate) fn positive_quotient_bounds(numerator: i128, denominator: i128) -> (i128, i128) {
    let quotient = numerator / denominator;
    let remainder = numerator % denominator;
    // A negative remainder requires a downward correction; a positive one an
    // upward correction. At either signed limit the remainder must be zero,
    // so neither correction can wrap. This also lets callers discard an
    // unused endpoint without retaining an impossible overflow panic path.
    (
        quotient.wrapping_sub(i128::from(remainder < 0)),
        quotient.wrapping_add(i128::from(remainder > 0)),
    )
}

/// Exact integer floor and ceiling of the rational value `numerator / denominator`.
///
/// Returns `(floor, ceiling)`, equal precisely for an integral quotient. These
/// are numerical bounds on the rational value, not a claim that a discrete
/// integer set contains a noninteger value. Neither endpoint is selected as a
/// replacement for the exact ratio.
///
/// A zero denominator returns [`IntervalError::ContainsZero`]. The sole
/// unrepresentable quotient, `i128::MIN / -1`, returns [`IntervalError::Overflow`].
/// Both denominator signs and signed extremes are supported without allocating,
/// changing rounding state or requiring arbitrary precision.
///
/// ```
/// use hyperinterval::integer_quotient_bounds;
/// assert_eq!(integer_quotient_bounds(-7, 3).unwrap(), (-3, -2));
/// assert_eq!(integer_quotient_bounds(-7, -3).unwrap(), (2, 3));
/// ```
///
/// To enclose a real interval, take the floor of its lower edge and the
/// ceiling of its upper edge. For example, at three cycles per microsecond
/// with zero offset, even a single cycle count can fall between nanoseconds.
/// Rounding inward would discard that instant.
///
/// ```
/// use hyperinterval::integer_quotient_bounds;
/// let nanos = |cycles: i128| integer_quotient_bounds(cycles * 1_000, 3).unwrap();
/// let (lower, upper) = nanos(3_004);
/// assert_eq!((lower, upper), (1_001_333, 1_001_334));
/// let (_, last) = nanos(3_005);
/// assert_eq!((lower, last), (1_001_333, 1_001_667));
/// ```
#[inline]
pub fn integer_quotient_bounds(
    numerator: i128,
    denominator: i128,
) -> Result<(i128, i128), IntervalError> {
    if denominator > 0 {
        return Ok(positive_quotient_bounds(numerator, denominator));
    }
    if denominator == 0 {
        return Err(IntervalError::ContainsZero);
    }
    // Do not negate a signed minimum merely to normalize the denominator.
    let quotient = numerator
        .checked_div(denominator)
        .ok_or(IntervalError::Overflow)?;
    let inexact = numerator % denominator != 0;
    Ok((
        quotient - i128::from(inexact && numerator > 0),
        quotient + i128::from(inexact && numerator < 0),
    ))
}
