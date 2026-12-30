//! Write rounded decimal magnitudes directly into a reserved string.
//! Fixed and scientific output share ties-to-even division. The formatter
//! checks text and table reservations. BigUint limb storage is separate.

use super::scientific::{MAX_DECIMAL_DIGITS, ScientificCase};
use crate::Problem;
use core::fmt::Write;
use num::{BigUint, Integer, One, ToPrimitive, Zero};

/// One decimal chunk fits in a u64, including nineteen nines.
const CHUNK: usize = 19;
/// Small conversion uses at most eight base-10^19 chunks on the stack.
const CHUNKS: usize = 8;
/// Larger magnitudes split into blocks of this many digits, then multiples of two.
const BLOCK: usize = CHUNK * CHUNKS;

/// Bound temporary decimal powers before narrowing the exponent.
pub(super) fn ten_to(exponent: usize) -> Result<BigUint, Problem> {
    if exponent > MAX_DECIMAL_DIGITS {
        return Err(Problem::Exhausted);
    }
    Ok(BigUint::from(10_u8).pow(exponent as u32))
}

/// A b-bit unsigned integer is below 2^b. Use log10(2) < 30103/100000
/// as an upper bound, counting one digit for zero. Inputs here have at
/// most four million source bits plus a million decimal places and carry.
fn digit_bound(value: &BigUint) -> usize {
    (value.bits() * 30103 / 100000) as usize + 1
}

/// Exact length of a nonzero rational component within the source bit cap.
/// The bounds 0.3010299 < log10(2) < 0.30103 leave at most two possible
/// lengths for up to four million bits. Compare at the separating decade.
/// Above the power limit, divide away the excess first. For integers,
/// floor(n/10^a) >= 10^b exactly when n >= 10^(a+b).
pub(super) fn digit_count(value: &BigUint) -> Result<usize, Problem> {
    if let Some(word) = value.to_u128() {
        return Ok(word.ilog10() as usize + 1);
    }
    let upper = digit_bound(value);
    let lower = ((value.bits() - 1) * 3010299 / 10000000) as usize + 1;
    if upper == lower {
        return Ok(upper);
    }
    let reaches = if lower > MAX_DECIMAL_DIGITS {
        value / ten_to(lower - MAX_DECIMAL_DIGITS)? >= ten_to(MAX_DECIMAL_DIGITS)?
    } else {
        value >= &ten_to(lower)?
    };
    Ok(lower + usize::from(reaches))
}

/// Try to round |n/d| times 10^places with one word. Compare the
/// remainder to its complement to avoid doubling overflow. A nonzero
/// remainder leaves space to increment the quotient. Zero needs no scale.
fn scaled_word(n: &BigUint, d: &BigUint, places: usize) -> Option<u128> {
    if n.is_zero() {
        return Some(0);
    }
    let scale = 10_u128.checked_pow(u32::try_from(places).ok()?)?;
    let numerator = n.to_u128()?.checked_mul(scale)?;
    let denominator = d.to_u128()?;
    let (quotient, remainder) = numerator.div_rem(&denominator);
    let complement = denominator - remainder;
    let up = remainder > complement || (remainder == complement && quotient.is_odd());
    Some(quotient + u128::from(up))
}

/// Append a word with at least the requested number of digits. Large
/// padding counts can exceed the format machinery's dynamic width range.
/// The caller has reserved all digits, including leading zeros.
fn append_word(text: &mut String, word: u128, width: usize) -> Result<(), Problem> {
    // A u128 has at most 39 digits. Above that width the excess
    // consists entirely of zeros, independent of the value.
    if width > 39 {
        text.extend(core::iter::repeat_n('0', width - 39));
    }
    write!(text, "{word:0width$}", width = width.min(39)).map_err(|_| Problem::Exhausted)
}

/// Convert an integer below 10^BLOCK without allocating limb quotients.
/// Each incoming binary limb transforms the decimal prefix P into
/// P * 2^64 + limb. The inner step is below 10^19 * 2^64, so its
/// quotient fits u64 and no prefix needs more chunks than the result.
/// Emit the highest chunk first. Every subsequent chunk has full width.
fn append_leaf(text: &mut String, value: &BigUint, width: usize) -> Result<(), Problem> {
    if let Some(word) = value.to_u128() {
        return append_word(text, word, width);
    }
    let base = 10_u128.pow(CHUNK as u32);
    let mut chunks = [0_u64; CHUNKS];
    let mut used = 0;
    for limb in value.iter_u64_digits().rev() {
        let mut carry = u128::from(limb);
        for chunk in &mut chunks[..used] {
            let x = (u128::from(*chunk) << 64) | carry;
            *chunk = (x % base) as u64;
            carry = x / base;
        }
        while carry != 0 {
            chunks[used] = (carry % base) as u64;
            carry /= base;
            used += 1;
        }
    }
    let (head, tail) = chunks[..used].split_last().expect("nonzero magnitude");
    append_word(
        text,
        u128::from(*head),
        width.saturating_sub(CHUNK * tail.len()),
    )?;
    for chunk in tail.iter().rev() {
        write!(text, "{chunk:0CHUNK$}").map_err(|_| Problem::Exhausted)?;
    }
    Ok(())
}

/// Split at powers 10^(BLOCK * 2^k). Pad the remainder to the split width,
/// even when it vanishes. A quotient larger than the largest allowed
/// divisor can reuse that divisor. Every split shortens the number.
/// A value below the first entry fits a stack leaf. Only the original
/// string receives digits.
fn append_blocks(
    text: &mut String,
    value: &BigUint,
    width: usize,
    mut powers: &[BigUint],
) -> Result<(), Problem> {
    while let Some(divisor) = powers.last() {
        if value >= divisor {
            let split = BLOCK << (powers.len() - 1);
            let (high, low) = value.div_rem(divisor);
            append_blocks(text, &high, width.saturating_sub(split), powers)?;
            return append_blocks(text, &low, split, &powers[..powers.len() - 1]);
        }
        powers = &powers[..powers.len() - 1];
    }
    append_leaf(text, value, width)
}

/// Append an arbitrary-width rounded integer, using the word path when
/// possible. Square each divisor once per call and borrow it at every
/// recursive split of the corresponding width. Reserve the complete table
/// before the first push. Multiplication and division may allocate limbs.
fn append_wide(text: &mut String, value: &BigUint, width: usize) -> Result<(), Problem> {
    let bound = digit_bound(value);
    if bound <= BLOCK {
        return append_leaf(text, value, width);
    }
    let max_split = (bound - 1).min(MAX_DECIMAL_DIGITS);
    let slots = (max_split / BLOCK).ilog2() as usize + 1;
    let mut powers = Vec::new();
    powers
        .try_reserve_exact(slots)
        .map_err(|_| Problem::Exhausted)?;
    powers.push(ten_to(BLOCK)?);
    for i in 1..slots {
        powers.push(&powers[i - 1] * &powers[i - 1]);
    }
    append_blocks(text, value, width, &powers)
}

/// Round an admitted magnitude at the requested decimal grid. The
/// denominator is positive. Scientific input is zero or in [1,10), with
/// its decimal exponent supplied separately. Fixed output may have many
/// integer digits. Keep a negative sign even for a rounded zero.
/// Reserve the sign, decimal point, all padded digits and, when present,
/// the exponent marker, sign and at most seven exponent digits.
pub(super) fn rounded_text(
    n: &BigUint,
    d: &BigUint,
    negative: bool,
    places: usize,
    scientific: Option<(ScientificCase, i64)>,
) -> Result<String, Problem> {
    let width = places + 1;
    let suffix = if scientific.is_some() { 9 } else { 0 };
    let reserve = |digits: usize| {
        let mut text = String::new();
        text.try_reserve_exact(digits.max(width) + 2 + suffix)
            .map_err(|_| Problem::Exhausted)?;
        if negative {
            text.push('-');
        }
        Ok::<_, Problem>(text)
    };
    let mut text = if let Some(word) = scaled_word(n, d, places) {
        let mut text = reserve(word.checked_ilog10().unwrap_or(0) as usize + 1)?;
        append_word(&mut text, word, width)?;
        text
    } else {
        let numerator = n * ten_to(places)?;
        let (mut rounded, remainder) = numerator.div_rem(d);
        let twice = remainder << 1_usize;
        if &twice > d || (&twice == d && rounded.is_odd()) {
            rounded += BigUint::one();
        }
        let mut text = reserve(digit_bound(&rounded))?;
        append_wide(&mut text, &rounded, width)?;
        text
    };
    // The only scientific carry is 10^(places+1). Dropping its last
    // zero and increasing the exponent preserves the rounded value.
    let carry = scientific.is_some() && text.len() - usize::from(negative) > width;
    if carry {
        text.pop();
    }
    if places != 0 {
        text.insert(text.len() - places, '.');
    }
    if let Some((case, exponent)) = scientific {
        text.push(match case {
            ScientificCase::Lower => 'e',
            ScientificCase::Upper => 'E',
        });
        write!(text, "{}", exponent + i64::from(carry)).map_err(|_| Problem::Exhausted)?;
    }
    Ok(text)
}

/// Check the logarithm bounds by exact integer powers. Raising the first
/// comparison to the hundredth power gives the lower bound because
/// (99/100)^100 > 1/10. At the source bit cap, the two exponents used
/// for digit counts differ by less than one before taking floors.
#[test]
fn decimal_length_estimate_is_bracketed() {
    let binary = BigUint::one() << 100_000_usize;
    let decimal = ten_to(30_103).unwrap();
    assert!(binary < decimal);
    assert!(binary * 100_u8 > decimal * 99_u8);
    assert!(BigUint::from(99_u8).pow(100) > ten_to(199).unwrap());
    let bits = super::scientific::MAX_RATIONAL_BITS;
    assert!(bits * 3_010_300 - (bits - 1) * 3_010_299 < 10_000_000);
    for exponent in [38, 39, 40, 76, 121, 256, 4096] {
        let power = ten_to(exponent).unwrap();
        assert_eq!(digit_count(&(&power - 1_u8)), Ok(exponent));
        assert_eq!(digit_count(&power), Ok(exponent + 1));
        assert_eq!(digit_count(&(&power + 1_u8)), Ok(exponent + 1));
    }
}
