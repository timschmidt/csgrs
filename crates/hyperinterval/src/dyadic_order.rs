//! Exact point order without expanding an irrelevant exponent gap.
use crate::{DyadicBudget, IntervalError};
use core::cmp::Ordering;
use num_bigint::BigInt;
use num_traits::Zero;

/// Order two stored signed dyadic endpoints under the shared comparison budget.
pub(crate) fn compare(
    a: &BigInt,
    e: i32,
    b: &BigInt,
    f: i32,
    budget: &mut DyadicBudget,
) -> Result<Ordering, IntervalError> {
    compare_scaled(a, e, b, f, 0, budget)
}

/// Compare against a virtually scaled right endpoint using sign and leading bit
/// before aligning mantissas. The exponent sum fits in i128 for every i64 shift.
pub(crate) fn compare_scaled(
    a: &BigInt,
    e: i32,
    b: &BigInt,
    f: i32,
    shift: i64,
    budget: &mut DyadicBudget,
) -> Result<Ordering, IntervalError> {
    budget.reserve(a.bits().max(b.bits()), 1, false)?;

    let (e, f) = (i128::from(e), i128::from(f) + i128::from(shift));
    if e == f {
        return Ok(a.cmp(b));
    }
    let sa = a.cmp(&BigInt::zero());
    let sb = b.cmp(&BigInt::zero());
    if sa != sb {
        return Ok(sa.cmp(&sb));
    }
    if sa == Ordering::Equal {
        return Ok(Ordering::Equal);
    }
    let size = (i128::from(a.bits()) + e).cmp(&(i128::from(b.bits()) + f));
    if size != Ordering::Equal {
        return Ok(if sa == Ordering::Less {
            size.reverse()
        } else {
            size
        });
    }
    // Equal top exponents make the aligned width no larger than the larger
    // existing mantissa. Charge before shifting, including on 32-bit hosts.
    budget.reserve(a.bits().max(b.bits()), 1, false)?;
    if e >= f {
        let shift = usize::try_from(e - f).map_err(|_| IntervalError::Overflow)?;
        Ok((a << shift).cmp(b))
    } else {
        let shift = usize::try_from(f - e).map_err(|_| IntervalError::Overflow)?;
        Ok(a.cmp(&(b << shift)))
    }
}
