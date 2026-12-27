/// Convert an unsigned grid value using a fixed 64- or 128-bit
/// payload. Supplying all bytes together lets the digit vector
/// reserve space for the known width instead of growing from an
/// empty vector. High zero bytes carry no mathematical significance.
/// This conversion can allocate and has no fallible storage contract.
pub(super) fn grid_magnitude(value: u128) -> BigUint {
    if value == 0 {
        BigUint::ZERO
    } else if let Ok(small) = u64::try_from(value) {
        BigUint::from_bytes_le(&small.to_le_bytes())
    } else {
        BigUint::from_bytes_le(&value.to_le_bytes())
    }
}

/// Multiply an integer by `2^p`, flooring the result when p is negative.
/// Arithmetic right shift rounds negative fractions toward negative infinity,
/// unlike the nearest-integer helpers below. Zero shift returns the owned input.
/// The unsigned shift magnitude handles i32::MIN without signed negation; large
/// left shifts can still allocate correspondingly large integers. No work,
/// allocation or cancellation budget is enforced by this helper.
pub(crate) fn shift(n: BigInt, p: Precision) -> BigInt {
    match 0.cmp(&p) {
        Ordering::Greater => n >> p.unsigned_abs(),
        Ordering::Equal => n,
        Ordering::Less => n << p,
    }
}

/// Round `n * 2^-p` to the nearest integer, with exact halfway cases toward positive infinity.
/// Nonpositive p scales exactly; positive p uses one guard-bit right shift,
/// adds one and shifts once more to implement the same tie rule for both signs.
/// The shared word planner represents the i32::MIN left shift as 2^31 positions
/// without signed overflow. A nonzero result can still grow by that many bits:
/// representable shift arithmetic is not an allocation or total-work bound.
/// Zero remains zero even at that endpoint. This is integer-leaf rounding,
/// not a correctly rounded conversion of an arbitrary computable expression.
///
/// Borrow the leaf. For whole-limb left shifts, form a fitting magnitude
/// in a word without first copying the source digits. Preserve the sign
/// separately so the full unsigned range is usable. An overwide shift
/// or product uses the arbitrary-precision operation.
pub(crate) fn scale_at_precision(n: &BigInt, p: Precision) -> BigInt {
    use num::ToPrimitive;
    let (round, bits) = crate::verified::word::approximation_scale_plan(p);
    if round {
        ((n >> bits) + signed::ONE.deref()) >> 1
    } else if (usize::BITS..u128::BITS).contains(&bits)
        && let Some(magnitude) = n.magnitude().to_u128()
        && let Some(scaled) = crate::verified::word::checked_shift_left(magnitude, bits)
    {
        BigInt::from_biguint(n.sign(), grid_magnitude(scaled))
    } else {
        n << bits
    }
}

/// Round `n * 2^p` to the nearest integer, choosing positive infinity at a tie.
/// Nonnegative p is an exact left shift; negative p uses a guard bit and the
/// arithmetic right shift. Thus scale(10, 2) is 40, scale(10, -2) is 3, and
/// scale(-10, -2) is -2. The exponent sign is opposite to scale_at_precision.
/// Product samples can carry a combined grid shift wider than one native precision.
/// A right shift uses its unsigned magnitude. Large left shifts still require
/// enough storage for the resulting integer.
pub(crate) fn scale(n: BigInt, p: impl Into<i64>) -> BigInt {
    let p = p.into();
    if p >= 0 {
        n << p
    } else {
        let adj = (n >> (p + 1).unsigned_abs()) + signed::ONE.deref();
        adj >> 1
    }
}
