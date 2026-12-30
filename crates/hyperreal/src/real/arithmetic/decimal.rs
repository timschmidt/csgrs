//! Checked fixed and adaptive decimal output and an explicitly diagnostic display view.

use super::Real;
use super::scientific::{MAX_DECIMAL_DIGITS, MAX_RATIONAL_BITS, round_rational};
use crate::{Problem, Rational, ScientificCase};
use core::fmt;
use num::bigint::BigUint;
use num::{Integer, One, ToPrimitive};

/// Checked decimal output and a borrowed diagnostic wrapper over the same rounding path.
impl Real {
    /// Round to exactly `decimal_places` fractional digits without switching
    /// to scientific notation. Round to nearest, with ties to even. A negative
    /// input that rounds to zero keeps its sign. The result certifies the
    /// rounding decision only. Use the original value for exact predicates.
    ///
    /// Exact rationals use integer division. For other values, require agreement
    /// of both scaled enclosure endpoints down to `min_precision`. The same
    /// request limits, cancellation checks and typed errors as
    /// [`Self::try_scientific`] apply, including [`Problem::UnknownZero`] if
    /// refinement cannot separate an unresolved expression from zero. Work
    /// and storage also depend on the integer digits of the result.
    ///
    /// ```
    /// use hyperreal::Real;
    /// let small: Real = "1.5e-8".parse()?;
    /// assert_eq!(small.try_fixed_decimal(8, -128)?, "0.00000002");
    /// # Ok::<(), hyperreal::Problem>(())
    /// ```
    pub fn try_fixed_decimal(
        &self,
        decimal_places: usize,
        min_precision: i32,
    ) -> Result<String, Problem> {
        self.certify_rounding(decimal_places, min_precision, |value| {
            if let Some(rounded) = scaled_word(value, decimal_places) {
                return fixed_word_text(value.is_negative(), rounded, decimal_places);
            }
            round_fixed(value, decimal_places)
        })
    }

    /// Return a certified rounded decimal with a deterministic notation choice.
    ///
    /// Values whose magnitude is in `[2^-19, 2^60)` use fixed notation with
    /// `decimal_places` digits after the decimal point. Other values, including
    /// exact zero, use lowercase scientific notation with `decimal_places`
    /// digits after the leading digit. Rounding is to nearest, with exact ties
    /// going to an even last digit. A fixed-notation result can round to zero;
    /// it retains the sign of the source. This is a lossy presentation boundary,
    /// not exact serialization or a source for geometric predicates.
    ///
    /// The magnitude window resembles the older alternate formatter's choice,
    /// but is defined by exact values rather than a cached leading-bit estimate.
    /// Values at a window boundary can therefore select a different notation.
    ///
    /// # Errors and limits
    ///
    /// Uses the precision schedule, resource guards and abort handling of
    /// [`Self::try_scientific`]. Returns [`Problem::UnknownZero`] if the finite
    /// enclosure search cannot separate the value from zero, and
    /// [`Problem::Exhausted`] if rounding or notation remains ambiguous
    /// or a conversion resource limit is exceeded. An observed stop on
    /// non-rational storage gives [`Problem::Cancelled`]. A positive
    /// `min_precision` returns [`Problem::OutOfRange`]. The requested refinement
    /// floor does not bound all work within an underlying approximation.
    ///
    /// ```
    /// use hyperreal::Real;
    /// let ordinary: Real = "0.125".parse()?;
    /// let tiny: Real = "1e-40".parse()?;
    /// assert_eq!(ordinary.try_decimal(3, -128)?, "0.125");
    /// assert_eq!(tiny.try_decimal(3, -128)?, "1.000e-40");
    /// # Ok::<(), hyperreal::Problem>(())
    /// ```
    pub fn try_decimal(
        &self,
        decimal_places: usize,
        min_precision: i32,
    ) -> Result<String, Problem> {
        self.certify_rounding(decimal_places, min_precision, |value| {
            round_adaptive(value, decimal_places)
        })
    }

    /// Borrow an adaptive decimal view for human-readable diagnostics.
    ///
    /// The formatter's precision selects the decimal places as in
    /// [`Self::try_decimal`]. Without an explicit precision, it uses 32 places
    /// and removes trailing fractional zeros. Numeric conversion failures are
    /// printed as markers such as `[UnknownZero]`, `[Cancelled]` or `[Exhausted]`.
    /// The view never substitutes numeric zero for a failed conversion.
    ///
    /// Use [`Self::try_decimal`] when the caller must handle a typed failure.
    /// This view is for logs, diagnostic messages and interactive answers;
    /// its output must not be used as machine numeric serialization.
    ///
    /// ```
    /// use hyperreal::Real;
    /// let value: Real = "1/8".parse().unwrap();
    /// assert_eq!(format!("{:.3}", value.diagnostic_decimal(-128)), "0.125");
    /// assert_eq!(format!("{}", value.diagnostic_decimal(-128)), "0.125");
    /// ```
    pub fn diagnostic_decimal(&self, min_precision: i32) -> impl fmt::Display + '_ {
        /// Borrow a scalar and its requested refinement floor until formatting occurs.
        struct DiagnosticDecimal<'a> {
            /// Authoritative source value, never replaced by the resulting diagnostic string.
            value: &'a Real,
            /// Floor forwarded to checked conversion, with validity tested there.
            min_precision: i32,
        }

        /// Render checked output or a nonnumeric failure marker without replacing the exact source.
        impl fmt::Display for DiagnosticDecimal<'_> {
            /// Trim only default-precision mantissa zeros, then apply integral sign/width padding.
            /// Failure markers are written directly and do not receive this numeric padding.
            fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                let precision = f.precision();
                let mut text = match self
                    .value
                    .try_decimal(precision.unwrap_or(32), self.min_precision)
                {
                    Ok(text) => text,
                    Err(problem) => return write!(f, "[{problem:?}]"),
                };
                if precision.is_none() {
                    let end = text.find('e').unwrap_or(text.len());
                    if text[..end].contains('.') {
                        let trimmed = text[..end]
                            .trim_end_matches('0')
                            .trim_end_matches('.')
                            .len();
                        // Restrict trimming to the mantissa; exponent zeros
                        // belong to the value and must never be removed.
                        text.replace_range(trimmed..end, "");
                    }
                }
                match text.strip_prefix('-') {
                    Some(magnitude) => f.pad_integral(false, "", magnitude),
                    None => f.pad_integral(true, "", &text),
                }
            }
        }

        DiagnosticDecimal {
            value: self,
            min_precision,
        }
    }
}

/// Round an exact rational using the unrounded magnitude to choose notation.
/// Reject oversized rational parts, then use fixed output on [2^-19, 2^60)
/// and lowercase scientific output elsewhere, including zero. A rounding carry
/// does not reselect notation. The caller has already bounded places; this
/// helper also inherits the selected rounding routine's resource failures.
fn round_adaptive(value: &Rational, places: usize) -> Result<String, Problem> {
    if value.numerator().bits() > MAX_RATIONAL_BITS
        || value.denominator().bits() > MAX_RATIONAL_BITS
    {
        return Err(Problem::Exhausted);
    }
    let magnitude = if value.is_negative() {
        -value
    } else {
        value.clone()
    };
    let minimum = Rational::fraction(1, 1 << 19).expect("nonzero denominator");
    let maximum = Rational::new(1 << 60);
    if magnitude < minimum || magnitude >= maximum {
        return round_rational(value, places, ScientificCase::Lower);
    }
    round_fixed(value, places)
}

/// Try the fixed-place scaling in one unsigned word. An oversized operand,
/// power or product defers to the arbitrary-precision quotient. Compare the
/// remainder to its complement to avoid overflow when doubling it. Increment
/// only for a nonzero remainder, when the quotient is strictly below u128::MAX.
fn scaled_word(value: &Rational, places: usize) -> Option<u128> {
    let scale = 10_u128.checked_pow(u32::try_from(places).ok()?)?;
    let numerator = value.numerator().to_u128()?.checked_mul(scale)?;
    let denominator = value.denominator().to_u128()?;
    let (quotient, remainder) = numerator.div_rem(&denominator);
    let complement = denominator - remainder;
    let up = remainder > complement || (remainder == complement && quotient.is_odd());
    Some(quotient + u128::from(up))
}

/// Place the decimal point in the rounded magnitude. Reserve a single
/// output buffer for at least one whole digit, optional sign and point,
/// and at most 38 fractional digits as guaranteed by [`scaled_word`].
fn fixed_word_text(negative: bool, rounded: u128, places: usize) -> Result<String, Problem> {
    use core::fmt::Write;
    let width = places + 1;
    let digits = rounded.checked_ilog10().unwrap_or(0) as usize + 1;
    let mut text = String::new();
    text.try_reserve(digits.max(width) + 2)
        .map_err(|_| Problem::Exhausted)?;
    if negative {
        text.push('-');
    }
    write!(text, "{rounded:0width$}").map_err(|_| Problem::Exhausted)?;
    if places != 0 {
        text.insert(text.len() - places, '.');
    }
    Ok(text)
}

/// Round a rational to a fixed number of fractional digits, ties to even.
/// Check rational parts and decimal scaling before multiplication. Reserve
/// space for the rounded integer and any leading fractional zeros. Only
/// this string reservation is fallible here. BigUint allocation is separate.
/// Retain the source's negative sign even when its rounded magnitude is zero.
fn round_fixed(value: &Rational, places: usize) -> Result<String, Problem> {
    if places > MAX_DECIMAL_DIGITS
        || value.numerator().bits() > MAX_RATIONAL_BITS
        || value.denominator().bits() > MAX_RATIONAL_BITS
    {
        return Err(Problem::Exhausted);
    }
    let numerator = value.numerator() * BigUint::from(10_u8).pow(places as u32);
    let denominator = value.denominator();
    let (mut rounded, remainder) = numerator.div_rem(denominator);
    let twice_remainder = remainder << 1_usize;
    if &twice_remainder > denominator || (&twice_remainder == denominator && rounded.is_odd()) {
        rounded += BigUint::one();
    }
    let digits = rounded.to_str_radix(10);
    let mut text = String::new();
    text.try_reserve(digits.len().max(places) + 3)
        .map_err(|_| Problem::Exhausted)?;
    if value.is_negative() {
        text.push('-');
    }
    if places == 0 {
        text.push_str(&digits);
    } else if digits.len() > places {
        let split = digits.len() - places;
        text.push_str(&digits[..split]);
        text.push('.');
        text.push_str(&digits[split..]);
    } else {
        text.push_str("0.");
        text.extend(core::iter::repeat_n('0', places - digits.len()));
        text.push_str(&digits);
    }
    Ok(text)
}
