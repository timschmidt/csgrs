use core::fmt;

/// Present canonical parts as an integer, mixed fraction or truncated decimal.
///
/// Default output uses an integer for denominator one, `n/d` for a proper
/// fraction, and `whole remainder/d` for an improper fraction. A leading minus
/// applies to the entire value. Mixed fractions are presentation text: `FromStr`
/// does not accept their intervening space, so Display is not a general replay
/// format. Marked unreduced storage is canonicalized before formatting.
///
/// For nonintegers, alternate formatting (`#`) performs decimal long division,
/// truncating toward zero after at most the requested precision (default 1,000
/// fractional digits). It stops early at a zero remainder and does not round or
/// pad trailing zeros. Precision zero still prints the decimal point. Integers
/// ignore alternate/precision and use integral padding. Nonintegers honor the
/// explicit plus flag but ignore width, alignment and zero-padding flags.
///
/// Formatting propagates sink errors. For a canonical noninteger whose
/// numerator and largest possible scaled remainder `10 * (denominator - 1)`
/// fit in `u128`, alternate display needs no heap storage for arithmetic.
/// Wider fractions reuse a variable-size remainder. Reduction, arithmetic and
/// output have no local work, memory or cancellation budget. The precision
/// limits fractional digits only.
///
/// ```
/// use hyperreal::Rational;
/// let value = Rational::fraction(5, 3).unwrap();
/// assert_eq!(value.to_string(), "1 2/3");
/// assert_eq!(format!("{value:#.3}"), "1.666");
/// assert_eq!(format!("{value:#.0}"), "1.");
/// assert_eq!(format!("{:#.4}", Rational::fraction(1, 8).unwrap()), "0.125");
/// ```
impl fmt::Display for Rational {
    /// Delegate to a cached canonical value, then apply the selected presentation.
    ///
    /// Integer output uses `pad_integral`; fractional output writes sign and
    /// components directly. Decimal digits are exact quotient/remainder steps
    /// until termination or truncation. Dispatch events describe the chosen local
    /// path. For integer and fraction output, infer a radix label from the
    /// size of each planned decimal component. Omit a zero whole part in a
    /// proper fraction. Alternate long division has its own aggregate event.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let canonical = self.canonicalized_ref();
        if !std::sync::Arc::ptr_eq(&self.0, &canonical.0) {
            return fmt::Display::fmt(canonical, f);
        }
        if self.denominator.is_one() {
            crate::trace_dispatch!("rational_algorithm", "binary-to-radix", "integer");
            trace_rational_radix_output_algorithm!(&self.numerator);
            let int = self.numerator.to_string();
            return f.pad_integral(self.sign != Minus, "", &int);
        }

        if self.sign == Minus {
            f.write_str("-")?;
        } else if f.sign_plus() {
            f.write_str("+")?;
        }
        if f.alternate() {
            crate::trace_dispatch!(
                "rational_algorithm",
                "binary-to-radix",
                "rational-repeated-digit-division"
            );
            self.fmt_decimal_magnitude(f)
        } else {
            crate::trace_dispatch!("rational_algorithm", "binary-to-radix", "mixed-fraction");
            let whole = &self.numerator / &self.denominator;
            let round = &whole * &self.denominator;
            let left = &self.numerator - &round;
            let proper = whole.is_zero();
            if !proper {
                trace_rational_radix_output_algorithm!(&whole);
            }
            trace_rational_radix_output_algorithm!(&left);
            trace_rational_radix_output_algorithm!(&self.denominator);
            if proper {
                write!(f, "{left}/{}", self.denominator)
            } else {
                write!(f, "{whole} {left}/{}", self.denominator)
            }
        }
    }
}

/// Exact digit generation for alternate display, independent of the parser's
/// decimal scale and the rounded decimal views on Real.
impl Rational {
    /// Stream a canonical noninteger after its sign. Write the point even
    /// at precision zero. Each step replaces a positive remainder `r < d`
    /// with `10r mod d` and emits the quotient, a single digit. Stop at the
    /// first zero remainder, precision limit or sink error.
    ///
    /// The word bound covers every step, including digits after leading
    /// zeros. Wider values need at most nine subtractions per digit. The
    /// remainder can grow to the width of `10 * (d - 1)` and may allocate.
    fn fmt_decimal_magnitude(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        use core::fmt::Write as _;
        use num::Integer as _;

        let digits = f.precision().unwrap_or(1000);
        if let (Some(n), Some(d)) = (self.numerator.to_u128(), self.denominator.to_u128())
            && d <= u128::MAX / 10 + 1
        {
            write!(f, "{}.", n / d)?;
            let mut remainder = n % d;
            for _ in 0..digits {
                let scaled = remainder * 10;
                let digit = (scaled / d) as u8;
                f.write_char(char::from(b'0' + digit))?;
                remainder = scaled % d;
                if remainder == 0 {
                    break;
                }
            }
            return Ok(());
        }

        let mut remainder = if self.numerator < self.denominator {
            f.write_str("0.")?;
            if digits == 0 {
                return Ok(());
            }
            self.numerator.clone()
        } else {
            let (whole, remainder) = self.numerator.div_rem(&self.denominator);
            write!(f, "{whole}.")?;
            remainder
        };
        for _ in 0..digits {
            remainder *= 10_u32;
            let mut digit = b'0';
            while remainder >= self.denominator {
                remainder -= &self.denominator;
                digit += 1;
            }
            f.write_char(char::from(digit))?;
            if remainder.is_zero() {
                break;
            }
        }
        Ok(())
    }
}

/// Shared exact decimal parsing helpers and the scientific-expansion guard.
///
/// Word parsing validates digits as it accumulates. Before arbitrary-width
/// conversion the parser checks the full unsigned digit sequence, so every
/// byte used to compute a positional scale represents one decimal digit.
impl Rational {
    /// Read the canonical mixed fraction produced by default Display for an improper noninteger.
    ///
    /// The leading minus applies to the whole magnitude. Require a nonzero whole part,
    /// a reduced proper remainder and the same decimal spelling as the formatter. Use
    /// `FromStr` for ordinary integers and single fractions. Work and output comparison
    /// scale with the input magnitudes. Errors from parsing either component,
    /// including a refused power table reservation, propagate before addition.
    ///
    /// ```
    /// use hyperreal::Rational;
    /// assert_eq!(Rational::from_mixed_fraction("-2 1/3"), Rational::fraction(-7, 3));
    /// ```
    pub fn from_mixed_fraction(text: &str) -> Result<Self, Problem> {
        let Some((whole, fraction)) = text.split_once(' ') else {
            return Err(Problem::ParseError);
        };
        let magnitude = whole.strip_prefix('-').unwrap_or(whole);
        let (numerator, denominator) = fraction.split_once('/').ok_or(Problem::ParseError)?;
        if ![magnitude, numerator, denominator]
            .iter()
            .all(|part| !part.is_empty() && part.bytes().all(|byte| byte.is_ascii_digit()))
        {
            return Err(Problem::ParseError);
        }
        let value = magnitude.parse::<Self>()? + fraction.parse::<Self>()?;
        let signed = if whole.starts_with('-') {
            -value
        } else {
            value
        };
        if signed.to_string() != text {
            return Err(Problem::ParseError);
        }
        Ok(signed)
    }

    // GMP reports a commonly large SET_STR crossover. Local paired benchmarks
    // put this backend's crossover between 5,120 digits (product tree slower)
    // and 10,240 digits (product tree faster), so retain the power-of-two
    // boundary between them.
    /// Byte-length threshold for the local product-tree decimal parser.
    ///
    /// The word parser is tried first regardless of length, so long leading-zero
    /// inputs that still fit u128 can bypass the tree. Otherwise lengths below
    /// 8,192 use the backend and lengths at/above it use recursive splitting.
    /// Tree leaves use half this threshold. The adjacent historical benchmark
    /// comment motivates this selection; it is not a new performance measurement.
    const RADIX_INPUT_DIVIDE_CONQUER_THRESHOLD: usize = 8192;

    // A textual significand already accounts for its own storage cost, but a
    // short scientific literal can otherwise request an effectively unbounded
    // numerator or denominator. Permit generous, useful exact inputs while
    // bounding exponent-only amplification to roughly 415 KiB of BigUint
    // limbs. Longer significands retain a proportional input-sized budget.
    /// Extra decimal-power allowance beyond the source significand byte count.
    ///
    /// This limits exponent-driven amplification of nonzero scientific literals,
    /// not source length, total allocations, arithmetic work or all parser paths.
    /// Wide construction charges the net scale after trailing-zero cancellation.
    /// Intermediate allocations and backend arithmetic have separate costs.
    const MAX_SCIENTIFIC_EXPANSION_DIGITS: usize = 1_000_000;

    /// Read a nonempty ASCII digit sequence into u128 by checked multiply/add.
    ///
    /// Leading zeros are accepted without a length cap. Empty input, nondigits or
    /// numeric overflow return `None`; once folding fails, later bytes are not
    /// visited. There is no allocation, sign handling or separator acceptance.
    #[inline]
    fn parse_decimal_word(digits: &[u8]) -> Option<u128> {
        if digits.is_empty() {
            return None;
        }
        digits.iter().try_fold(0_u128, |value, &digit| {
            let digit = digit.checked_sub(b'0')?;
            if digit > 9 {
                return None;
            }
            value.checked_mul(10)?.checked_add(u128::from(digit))
        })
    }

    /// Read two concatenated ASCII digit slices without allocating a joined buffer.
    ///
    /// At least one slice must be nonempty. The point's position is not represented
    /// in the result; callers separately account for fractional length. Checked
    /// u128 overflow or a nondigit returns `None` and stops the fold. Either slice
    /// may be empty, supporting `.5` and `5.` in the outer parser.
    #[inline]
    fn parse_decimal_word_parts(whole: &[u8], fraction: &[u8]) -> Option<u128> {
        if whole.is_empty() && fraction.is_empty() {
            return None;
        }
        whole
            .iter()
            .chain(fraction)
            .try_fold(0_u128, |value, &digit| {
                let digit = digit.checked_sub(b'0')?;
                if digit > 9 {
                    return None;
                }
                value.checked_mul(10)?.checked_add(u128::from(digit))
            })
    }

    /// Validate an optional exponent sign followed by at least one ASCII digit.
    ///
    /// Returns `(negative, magnitude)`. A syntactically valid magnitude too large
    /// for usize becomes `None`, preserving the distinction from `BadDecimal`.
    /// Scanning continues after overflow so a later nondigit still wins as a syntax
    /// error. The boolean records a minus even for zero. No exponent-sized integer
    /// is allocated and no input-length or total-scan budget is imposed.
    fn parse_scientific_exponent(exponent: &[u8]) -> Result<(bool, Option<usize>), Problem> {
        let (negative, digits) = match exponent.first() {
            Some(b'-') => (true, &exponent[1..]),
            Some(b'+') => (false, &exponent[1..]),
            _ => (false, exponent),
        };
        if digits.is_empty() {
            return Err(Problem::BadDecimal);
        }

        // Keep scanning after overflow so malformed input is still reported as
        // malformed rather than as a resource-limit error.
        let mut magnitude = Some(0_usize);
        for &byte in digits {
            let digit = byte.checked_sub(b'0').ok_or(Problem::BadDecimal)?;
            if digit > 9 {
                return Err(Problem::BadDecimal);
            }
            magnitude = magnitude.and_then(|value| {
                value
                    .checked_mul(10)
                    .and_then(|value| value.checked_add(usize::from(digit)))
            });
        }
        Ok((negative, magnitude))
    }

    /// Test the inclusive net-power allowance against source bytes plus one million.
    ///
    /// The addition saturates at usize::MAX. `source_digits` is the significand
    /// length without its decimal point/sign; scientific grammar makes those bytes
    /// ASCII digits. This boolean is an amplification gate, not a whole-operation
    /// resource receipt or a check for actual allocator exhaustion.
    #[inline]
    fn scientific_power_is_within_budget(power: usize, source_digits: usize) -> bool {
        power
            <= source_digits.saturating_add(Self::MAX_SCIENTIFIC_EXPANSION_DIGITS)
    }

    /// Construct an exact rational from a signed decimal significand and exponent.
    ///
    /// The caller supplies `Plus` or `Minus` separately and unsigned significand
    /// text with at most one point and at least one ASCII digit. Either side of
    /// the point may be empty. The exponent accepts one optional sign and digits;
    /// separators, extra signs/points and whitespace are rejected as `BadDecimal`.
    /// Both components are validated before a zero significand returns canonical
    /// zero, even if the exponent magnitude overflows usize.
    ///
    /// Nonzero values require a representable exponent and checked decimal-power
    /// arithmetic within the source-sized amplification allowance. A u128 scale
    /// and magnitude are preferred. The wider path removes trailing decimal
    /// zeros, checks the retained scale, then joins digit slices if needed.
    /// A denominator scale is reduced via binary cancellation when the final
    /// digit is even, is already coprime when that digit is odd and not five, or
    /// uses general reduction for five. These decisions preserve exact parts.
    ///
    /// `Exhausted` reports checked size/exponent conversion or reservation failures
    /// and the amplification guard; it is not evidence that every allocation/work
    /// limit is enforced. The wide power and digit buffer are constructed
    /// only after checking the normalized scale against the allowance. Backend
    /// powers, products and reductions have no total-work or cancellation hook.
    fn parse_scientific(
        sign: Sign,
        significand: &str,
        exponent: &str,
    ) -> Result<Self, Problem> {
        let (whole, fraction) = significand.split_once('.').unwrap_or((significand, ""));
        let source_digits = whole
            .len()
            .checked_add(fraction.len())
            .ok_or(Problem::Exhausted)?;
        if source_digits == 0 {
            return Err(Problem::BadDecimal);
        }

        let (exponent_negative, exponent_magnitude) =
            Self::parse_scientific_exponent(exponent.as_bytes())?;
        let word_magnitude =
            Self::parse_decimal_word_parts(whole.as_bytes(), fraction.as_bytes());
        if word_magnitude == Some(0) {
            // Zero does not need exponent materialization, but both the
            // significand and exponent have still been fully validated.
            crate::trace_dispatch!("rational", "parse", "scientific-zero");
            return Ok(Self::zero());
        }

        if word_magnitude.is_none()
            && (!whole.bytes().all(|byte| byte.is_ascii_digit())
                || !fraction.bytes().all(|byte| byte.is_ascii_digit()))
        {
            return Err(Problem::BadDecimal);
        }
        // Each count fits one pointer-sized word. The signed intermediate holds
        // both the point adjustment and subsequent cancellation on 32- and 64-bit targets.
        let exponent = exponent_magnitude.ok_or(Problem::Exhausted)? as i128;
        let signed_exponent = if exponent_negative { -exponent } else { exponent };
        let digit_power = signed_exponent - fraction.len() as i128;

        if let Some(magnitude) = word_magnitude
            && let Ok(exponent) = u32::try_from(digit_power.unsigned_abs())
            && let Some(scale) = 10_u128.checked_pow(exponent)
        {
            if digit_power < 0 {
                crate::trace_dispatch!("rational", "parse", "word-sized-scientific");
                let (positive, negative) = if sign == Minus {
                    (0, magnitude)
                } else {
                    (magnitude, 0)
                };
                return Ok(Self::from_word_magnitude_difference(
                    positive, negative, scale,
                ));
            }
            if let Some(magnitude) = magnitude.checked_mul(scale) {
                crate::trace_dispatch!("rational", "parse", "word-sized-scientific");
                return Ok(Self::from_primitive_integer(sign, magnitude));
            }
        }

        let trailing_zeros = fraction.bytes().rev()
            .chain(whole.bytes().rev())
            .take_while(|&byte| byte == b'0')
            .count();
        let power = digit_power + trailing_zeros as i128;
        let negative_power = power < 0;
        let power = usize::try_from(power.unsigned_abs()).map_err(|_| Problem::Exhausted)?;
        if !Self::scientific_power_is_within_budget(power, source_digits) {
            return Err(Problem::Exhausted);
        }
        let power = u32::try_from(power).map_err(|_| Problem::Exhausted)?;

        let retained = source_digits - trailing_zeros;
        let digits = if retained <= whole.len() {
            std::borrow::Cow::Borrowed(&whole.as_bytes()[..retained])
        } else {
            let mut digits = Vec::new();
            digits.try_reserve_exact(retained).map_err(|_| Problem::Exhausted)?;
            digits.extend_from_slice(whole.as_bytes());
            digits.extend_from_slice(&fraction.as_bytes()[..retained - whole.len()]);
            std::borrow::Cow::Owned(digits)
        };
        let mut magnitude = Self::parse_decimal_magnitude(&digits, Problem::BadDecimal)?;
        if power == 0 {
            crate::trace_dispatch!("rational", "parse", "scientific-integer");
            return Ok(Self::from_integer_magnitude(sign, magnitude));
        }

        let mut scale = TEN.pow(power);
        if negative_power {
            let final_digit = *digits.last().expect("scientific magnitude is nonzero");
            if final_digit.is_multiple_of(2) {
                // Removing trailing decimal zeroes proves this magnitude has
                // no factor of five. Cancel its binary factor directly and the
                // remaining parts are coprime without a general BigUint GCD.
                let common_shift = magnitude
                    .trailing_zeros()
                    .expect("scientific magnitude is nonzero")
                    .min(u64::from(power));
                if common_shift != 0 {
                    let common_shift =
                        usize::try_from(common_shift).map_err(|_| Problem::Exhausted)?;
                    magnitude >>= common_shift;
                    scale >>= common_shift;
                }
                crate::trace_dispatch!(
                    "rational",
                    "parse",
                    "scientific-binary-factor-cancel"
                );
                Ok(Self::from_fraction_parts(sign, magnitude, scale))
            } else if final_digit != b'5' {
                crate::trace_dispatch!("rational", "parse", "scientific-coprime-scale");
                Ok(Self::from_fraction_parts(sign, magnitude, scale))
            } else {
                crate::trace_dispatch!("rational", "parse", "scientific-five-factor-reduction");
                Ok(Self::from_fraction_parts_reduced(sign, magnitude, scale))
            }
        } else {
            crate::trace_dispatch!("rational", "parse", "scientific-numerator-scale");
            magnitude *= scale;
            Ok(Self::from_integer_magnitude(sign, magnitude))
        }
    }

    /// Reserve a local power table before parsing any product-tree leaves.
    ///
    /// At a fixed depth the spans differ in length by at most one, since
    /// each split takes floor and ceiling halves. Their right halves therefore
    /// have at most two distinct lengths. Following the larger half counts
    /// all internal levels, at most the bit width of a slice length. The
    /// slot count bounds table storage only. Each power owns separate limbs.
    fn decimal_tree_powers(mut width: usize) -> Result<Vec<(usize, BigUint)>, Problem> {
        let mut slots = 0;
        while width >= Self::RADIX_INPUT_DIVIDE_CONQUER_THRESHOLD / 2 {
            slots += 2;
            width = width.div_ceil(2);
        }
        let mut powers = Vec::new();
        powers
            .try_reserve_exact(slots)
            .map_err(|_| Problem::Exhausted)?;
        Ok(powers)
    }

    /// Parse an unsigned decimal magnitude through word, backend and tree paths.
    ///
    /// Digit-only nonempty ASCII input gives its exact integer value, subject to
    /// resources. The checked u128 path is attempted before the length threshold.
    /// Shorter fallback inputs use BigUint's radix-10 parser; larger ones allocate
    /// a per-call decimal-power cache and recurse. Refusal of the table
    /// reservation returns `Exhausted`. Backend limbs and products can still
    /// abort on allocation failure. No total-work cap applies.
    ///
    /// Return the caller's syntax error for an empty or nondigit component
    /// before reserving storage. Signs and punctuation belong to the caller.
    fn parse_decimal_magnitude(digits: &[u8], malformed: Problem) -> Result<BigUint, Problem> {
        if let Some(value) = Self::parse_decimal_word(digits) {
            crate::trace_dispatch!("rational_algorithm", "radix-to-binary", "word-sized");
            return Ok(BigUint::from(value));
        }
        if digits.is_empty() || !digits.iter().all(u8::is_ascii_digit) {
            return Err(malformed);
        }
        if digits.len() < Self::RADIX_INPUT_DIVIDE_CONQUER_THRESHOLD {
            crate::trace_dispatch!(
                "rational_algorithm",
                "radix-to-binary",
                "backend-chunked-multiply-add"
            );
            return BigUint::parse_bytes(digits, 10).ok_or(malformed);
        }

        crate::trace_dispatch!(
            "rational_algorithm",
            "radix-to-binary",
            "divide-conquer-product-tree"
        );
        let mut powers = Self::decimal_tree_powers(digits.len())?;
        Self::parse_decimal_magnitude_tree(digits, &mut powers).ok_or(malformed)
    }

    /// Combine decimal halves as left * 10^(right byte length) + right.
    ///
    /// For digit-only input this is the exact positional-value identity. Leaves
    /// shorter than 4,096 bytes delegate to BigUint; larger spans recurse left then
    /// right. Each distinct right length selects a power of ten by the
    /// number of decimal places, including leading zeros. Borrow that power
    /// for the product. The caller supplies an empty reserved table at the
    /// root. Descendants share it without eviction until this parse ends.
    ///
    /// Each entry must equal ten raised to its key. The outer helper checks
    /// all digits before recursion. A rejected backend leaf returns `None`.
    /// Recursion depth is logarithmic, with no bound on total limb storage.
    fn parse_decimal_magnitude_tree(
        digits: &[u8],
        powers: &mut Vec<(usize, BigUint)>,
    ) -> Option<BigUint> {
        if digits.len() < Self::RADIX_INPUT_DIVIDE_CONQUER_THRESHOLD / 2 {
            return BigUint::parse_bytes(digits, 10);
        }

        let midpoint = digits.len() / 2;
        let (left, right) = digits.split_at(midpoint);
        let left_value = Self::parse_decimal_magnitude_tree(left, powers)?;
        let right_value = Self::parse_decimal_magnitude_tree(right, powers)?;
        let places = right.len();
        let slot = powers
            .iter()
            .position(|&(key, _)| key == places)
            .unwrap_or_else(|| {
                // The root reserved room for every distinct split length.
                // Use the backend's usize power so a valid split length
                // cannot become a syntax error through narrowing to u32.
                powers.push((places, num::traits::Pow::pow(&*TEN, places)));
                powers.len() - 1
            });
        Some(left_value * &powers[slot].1 + right_value)
    }
}

/// Parse exact signed integers, fractions, decimals and scientific literals.
///
/// The decimal grammar uses ASCII digits and an optional leading sign.
/// Fractions are `numerator/denominator`; decimals permit `.5` and `5.`; scientific
/// forms add `e` or `E` and an optionally signed integer exponent. No floating-point
/// conversion occurs. Whitespace and Display's `whole remainder/denominator` mixed
/// notation are not accepted. After removing one leading sign, dispatch checks
/// scientific notation first, then slash, point and finally integer syntax.
///
/// Malformed input maps to `BadDecimal`, `BadFraction` or `BadInteger` according
/// to that selected branch. Zero denominators yield `DivideByZero`, including
/// `0/0`. A rejected product-tree table reservation, scientific exponent
/// amplification or checked size conversion can yield `Exhausted`. Backend
/// integer storage can still abort on allocation failure. For a wide
/// scientific literal, remove trailing significand zeros first. The absolute
/// exponent of the resulting scale must fit `u32` and may be at most one
/// million plus the number of significand digits. A nonzero fractional part
/// in the wide ordinary decimal path also requires a `u32` digit count.
/// Internal product-tree splits use slice lengths. The parser imposes no
/// total-work, memory or cancellation budget.
///
/// ```
/// use hyperreal::{Problem, Rational};
/// assert_eq!(".125e1".parse::<Rational>().unwrap(), Rational::fraction(5, 4).unwrap());
/// assert_eq!("9/18".parse::<Rational>().unwrap(), Rational::fraction(1, 2).unwrap());
/// assert_eq!("0/0".parse::<Rational>(), Err(Problem::DivideByZero));
/// assert_eq!("1 2/3".parse::<Rational>(), Err(Problem::BadFraction));
/// ```
impl std::str::FromStr for Rational {
    /// Syntax, zero-denominator or checked expansion/resource failure for this parse.
    /// Backend allocations are not all fallible through this error channel.
    type Err = Problem;

    /// Select a grammar branch after removing at most one leading sign.
    ///
    /// Checked word construction precedes arbitrary-width parsing in each branch.
    /// Fallback fractions reduce common factors; fallback decimals parse the whole
    /// and fractional pieces separately, reduce the fraction and add signed parts.
    /// A zero fractional piece returns the whole before constructing its scale.
    /// Each unsigned component must contain ASCII digits before positional
    /// scaling, regardless of which magnitude conversion handles it.
    fn from_str(s: &str) -> Result<Self, Problem> {
        let mut sign: Sign = Plus;
        let s = match s.as_bytes().first() {
            Some(b'-') => {
                sign = Minus;
                &s[1..]
            }
            Some(b'+') => &s[1..],
            _ => s,
        };
        if let Some((significand, exponent)) = s.split_once(['e', 'E']) {
            crate::trace_dispatch!("rational", "parse", "scientific");
            Self::parse_scientific(sign, significand, exponent)
        } else if let Some((n, d)) = s.split_once('/') {
            crate::trace_dispatch!("rational", "parse", "fraction");
            if let (Some(numerator), Some(denominator)) = (
                Self::parse_decimal_word(n.as_bytes()),
                Self::parse_decimal_word(d.as_bytes()),
            ) {
                if denominator == 0 {
                    return Err(Problem::DivideByZero);
                }
                crate::trace_dispatch!("rational", "parse", "word-sized-fraction");
                let (positive, negative) = if sign == Minus {
                    (0, numerator)
                } else {
                    (numerator, 0)
                };
                return Ok(Self::from_word_magnitude_difference(
                    positive,
                    negative,
                    denominator,
                ));
            }
            let numerator = Self::parse_decimal_magnitude(n.as_bytes(), Problem::BadFraction)?;
            if numerator.is_zero() {
                sign = NoSign;
            }
            let denominator = Self::parse_decimal_magnitude(d.as_bytes(), Problem::BadFraction)?;
            if denominator.is_zero() {
                return Err(Problem::DivideByZero);
            }
            Ok(Self::from_fraction_parts(sign, numerator, denominator).reduce())
        } else if let Some((i, d)) = s.split_once('.') {
            crate::trace_dispatch!("rational", "parse", "decimal");
            if let (Some(numerator), Ok(exponent)) = (
                Self::parse_decimal_word_parts(i.as_bytes(), d.as_bytes()),
                u32::try_from(d.len()),
            ) && let Some(denominator) = 10_u128.checked_pow(exponent)
            {
                crate::trace_dispatch!("rational", "parse", "word-sized-decimal");
                let (positive, negative) = if sign == Minus {
                    (0, numerator)
                } else {
                    (numerator, 0)
                };
                return Ok(Self::from_word_magnitude_difference(
                    positive,
                    negative,
                    denominator,
                ));
            }
            if i.is_empty() && d.is_empty() {
                return Err(Problem::BadDecimal);
            }
            let numerator = if i.is_empty() {
                BigUint::zero()
            } else {
                Self::parse_decimal_magnitude(i.as_bytes(), Problem::BadDecimal)?
            };
            let whole = if numerator.is_zero() {
                Self::from_parts_raw(NoSign, numerator, One::one())
            } else {
                Self::from_parts_raw(sign, numerator, One::one())
            };
            if d.is_empty() {
                return Ok(whole);
            }
            let numerator =
                Self::parse_decimal_magnitude(d.as_bytes(), Problem::BadDecimal)?;
            if numerator.is_zero() {
                return Ok(whole);
            }
            let exponent = u32::try_from(d.len()).map_err(|_| Problem::Exhausted)?;
            let denominator = TEN.pow(exponent);
            // Digits and 10^k may share factors. Stored parts must be reduced:
            // equality fast paths, hashing and dyadic facts read them directly.
            let fraction = Self::from_fraction_parts(sign, numerator, denominator).reduce();
            Ok(whole + fraction)
        } else {
            crate::trace_dispatch!("rational", "parse", "integer");
            if let Some(numerator) = Self::parse_decimal_word(s.as_bytes()) {
                crate::trace_dispatch!("rational", "parse", "word-sized-integer");
                return Ok(Self::from_primitive_integer(sign, numerator));
            }
            let numerator = Self::parse_decimal_magnitude(s.as_bytes(), Problem::BadInteger)?;
            if numerator.is_zero() {
                sign = NoSign;
            }
            Ok(Self::from_parts_raw(sign, numerator, One::one()))
        }
    }
}
