/// Approximate `1/c` in units of `2^p`, assuming an admitted nonzero child.
///
/// Certified magnitude facts, or magnitude refinement when unavailable, size the
/// integer dividend and divisor. A divisor sample that rounds to zero triggers
/// eight more bits of refinement. The final magnitude quotient rounds to nearest
/// with ties away from zero before restoring the divisor's sign; this does not
/// promise a correctly rounded reciprocal of the exact child.
///
/// A certified zero divisor panics before publication. A stop observed after a zero divisor sample
/// also returns zero as an abort placeholder, not a certified approximation.
/// The caller must handle cancellation before publishing or caching a result.
/// Magnitude probes and divisor samples both use the caller’s evaluation signal.
///
/// Plan in wide signed arithmetic. A required child grid finer than i32::MIN or
/// failure to separate the divisor at the usable precision floor panics.
/// A coarser demand uses the coarsest native divisor grid and its actual scale.
/// The 16,384 scale guard panics only after
/// a failed divisor sample is refined, so it is neither a general precision cap
/// nor a total work or allocation bound. A nonzero first sample bypasses it.
fn inverse(signal: &Option<Signal>, c: &Computable, p: Precision) -> BigInt {
    // A raw planning hint may overestimate a near-cancelled denominator by an
    // arbitrary amount. Use an exact magnitude or refine before sizing the
    // reciprocal's numerator and denominator approximations.
    let (sign, planned_msd) = c.certified_sign_and_msd();
    assert_ne!(sign, Some(Sign::NoSign), "reciprocal of a certified zero");
    let Some(msd) = planned_msd
        .flatten()
        .map(i128::from)
        .or_else(|| c.reciprocal_msd(signal, p))
    else {
        return Zero::zero();
    };
    let requested = 2 * msd + i128::from(p) - 4;
    if -i128::from(p) < requested {
        return Zero::zero();
    }
    let mut child_grid = Precision::try_from(requested.min(i128::from(Precision::MAX)))
        .expect("reciprocal divisor precision outside i32");
    let mut log_scale_factor = -i64::from(p) - i64::from(child_grid);

    let scaled_divisor = loop {
        let scaled = c.approx_signal(signal, child_grid);
        if !scaled.is_zero() {
            break scaled;
        }

        if should_stop(signal) {
            return Zero::zero();
        }

        // A rounded divisor can still vanish on the planned grid.
        child_grid = child_grid
            .checked_sub(8)
            .expect("reciprocal divisor precision outside i32");
        log_scale_factor += 8;
        if log_scale_factor > 16_384 {
            panic!("ArithmeticException");
        }
    };

    let dividend = signed::ONE.deref() << log_scale_factor;
    let abs_scaled_divisor = scaled_divisor.abs();
    let adj_dividend = dividend + (&abs_scaled_divisor >> 1);
    let result: BigInt = adj_dividend / abs_scaled_divisor;

    if scaled_divisor.sign() == Sign::Minus {
        -result
    } else {
        result
    }
}

/// Approximate `c1 + c2` in units of `2^p` using magnitude cutoffs before full addition.
///
/// Known zero forwards the other child. A cutoff of `p - 4` permits discarding
/// small contributions within the approximation error allowance; it does not
/// prove those contributions exactly zero. The certified same-sign branches
/// avoid treating possible cancellation as dominance. The fallback samples both
/// children at `p - 2`, sums their integers, and rounds with `scale`.
///
/// Read both certified facts left to right, then query missing magnitudes left
/// to right; retain that order for cache/proof reuse. All probes and samples
/// use `signal`. At the finest cutoff, sample on that grid. An unseparated
/// operand then has magnitude at most two cutoff units. There is no local stop
/// poll or total work bound. When the optional cutoff is too fine, use the
/// guarded sum directly. An unrepresentable mandatory child grid panics.
fn add(signal: &Option<Signal>, c1: &Computable, c2: &Computable, p: Precision) -> BigInt {
    // Addition first tries to bound an operand below the error allowance
    // at precision p. That dominates deep structural sums and avoids touching
    // tiny terms when signs/MSDs are already known.
    let extra = 4;
    let (sign1, planning_msd1) = c1.certified_sign_and_msd();
    let (sign2, planning_msd2) = c2.certified_sign_and_msd();
    if sign1 == Some(Sign::NoSign) {
        return c2.approx_signal(signal, p);
    }
    if sign2 == Some(Sign::NoSign) {
        return c1.approx_signal(signal, p);
    }
    let full_sum = || {
        let child_grid = addition_child_precision(p);
        scale(
            c1.approx_signal(signal, child_grid) + c2.approx_signal(signal, child_grid),
            -2,
        )
    };
    let Some(cutoff) = p.checked_sub(extra) else {
        return full_sum();
    };
    let probe_grid = cutoff.max(Precision::MIN + 1);
    let msd1 = planning_msd1
        .flatten()
        .map(i128::from)
        .or_else(|| c1.wide_msd(signal, probe_grid));
    let msd2 = planning_msd2
        .flatten()
        .map(i128::from)
        .or_else(|| c2.wide_msd(signal, probe_grid));

    match (msd1, msd2) {
        (None, None) => return Zero::zero(),
        (None, Some(_)) if sign2.is_some_and(|sign| sign != Sign::NoSign) => {
            return scale(c2.approx_signal(signal, cutoff), -extra);
        }
        (Some(_), None) if sign1.is_some_and(|sign| sign != Sign::NoSign) => {
            return scale(c1.approx_signal(signal, cutoff), -extra);
        }
        (Some(left), Some(_right))
            if sign1 == sign2
                && sign2.is_some_and(|sign| sign != Sign::NoSign)
                && left < i128::from(cutoff) =>
        {
            return scale(c2.approx_signal(signal, cutoff), -extra);
        }
        (Some(_left), Some(right))
            if sign1 == sign2
                && sign1.is_some_and(|sign| sign != Sign::NoSign)
                && right < i128::from(cutoff) =>
        {
            return scale(c1.approx_signal(signal, cutoff), -extra);
        }
        _ => (),
    }

    full_sum()
}

/// Leading-bit exponent of a nonzero dyadic sample, kept wide for subsequent grid arithmetic.
/// The exponent of the sample can exceed the native precision range even when the other
/// operand's required grid fits. This is a size estimate for the sample, not a certified binade
/// of the exact operand.
pub(super) fn msd_from_appr(prec: Precision, appr: &BigInt) -> i128 {
    crate::verified::word::wide_bit_length_msd(appr.bits(), 1, false, prec)
}

/// Convert a working grid derived from product magnitudes into a native sample request.
/// Above the coarsest native grid, sample at that grid and retain its actual exponent for
/// rescaling. A finer-than-representable grid panics before the child can publish a sample.
fn product_child_precision(grid: i128) -> Precision {
    Precision::try_from(grid.min(i128::from(Precision::MAX)))
        .expect("product child precision below i32::MIN")
}

/// Approximate `known * other` using an established magnitude anchor for `known`.
///
/// Sample `other` first at `p - known_msd - 3`; its nonzero sample's leading bit
/// then determines the precision needed from `known`. This asymmetric order
/// avoids first evaluating the expensive known-size child more finely than the
/// other operand requires. Rescale the integer product to units of `2^p`.
/// A zero sample returns zero at this demand, not an exact-zero certificate.
///
/// The anchor must come from the caller's certified/magnitude-query path, not
/// an arbitrary structural hint. Child samples carry `signal`; this helper adds
/// no stop poll or work limit. Both child requests follow `product_child_precision`.
fn multiply_with_known_msd(
    signal: &Option<Signal>,
    known: &Computable,
    known_msd: i128,
    other: &Computable,
    p: Precision,
) -> BigInt {
    // Evaluate the unknown-size operand first, then request only the precision
    // actually needed from the known-size operand. This asymmetric planning is
    // cheaper for products of exact scales and expensive transcendental nodes.
    let prec_other = product_child_precision(i128::from(p) - known_msd - 3);
    let appr_other = other.approx_signal(signal, prec_other);

    if appr_other.sign() == Sign::NoSign {
        return Zero::zero();
    }

    let msd_other = msd_from_appr(prec_other, &appr_other);
    let prec_known = product_child_precision(i128::from(p) - msd_other - 3);
    let appr_known = known.approx_signal(signal, prec_known);

    let scale_digits = i64::from(prec_known) + i64::from(prec_other) - i64::from(p);
    scale(appr_known * appr_other, scale_digits)
}

/// Choose a magnitude anchor and approximate the product in units of `2^p`.
///
/// Inspect certified facts in operand order, then query missing magnitudes at
/// `(p >> 1) - 1` (floor division by two before subtracting one). A certified
/// zero short-circuits; two unresolved magnitudes at this cutoff permit a zero
/// approximation. With one known magnitude use it as the anchor; with two use
/// the larger, preferring the left on a tie. The asymmetric helper evaluates
/// the other operand first. These cutoffs are not exact-zero classifications.
///
/// Magnitude probes and child samples use the same explicit evaluation signal.
/// Domain admission precedes these shortcuts. There is no local stop
/// poll, and fixed guard bits do not bound total work or precision arithmetic.
fn multiply(signal: &Option<Signal>, c1: &Computable, c2: &Computable, p: Precision) -> BigInt {
    // Prefer the operand with known larger magnitude as the precision anchor.
    // If neither magnitude is resolved at the planning cutoff, return a zero
    // approximation without evaluating both sides deeply.
    let half_prec = (p >> 1) - 1;
    let (sign1, msd1) = c1.certified_sign_and_msd();
    let (sign2, msd2) = c2.certified_sign_and_msd();
    if sign1 == Some(Sign::NoSign) || sign2 == Some(Sign::NoSign) {
        return Zero::zero();
    }
    let msd1 = msd1.flatten().map(i128::from).or_else(|| c1.wide_msd(signal, half_prec));
    let msd2 = msd2.flatten().map(i128::from).or_else(|| c2.wide_msd(signal, half_prec));

    match (msd1, msd2) {
        (None, None) => Zero::zero(),
        (Some(msd_op1), None) => multiply_with_known_msd(signal, c1, msd_op1, c2, p),
        (None, Some(msd_op2)) => multiply_with_known_msd(signal, c2, msd_op2, c1, p),
        (Some(msd_op1), Some(msd_op2)) if msd_op2 > msd_op1 => {
            multiply_with_known_msd(signal, c2, msd_op2, c1, p)
        }
        (Some(msd_op1), Some(_msd_op2)) => multiply_with_known_msd(signal, c1, msd_op1, c2, p),
    }
}

/// Approximate the fixed three-term sum of computable coefficients times rational values.
///
/// Evaluate indices zero, one, and two in that order at `p - 4`; each weighted
/// term requests eight additional coefficient guard bits relative to its exact
/// rational magnitude. Round the aggregate back by four bits. Truncation of
/// the three rational products is thus accounted for before the final rounding,
/// rather than building and rounding a separate general expression per term.
///
/// The aggregate guard grid and rational binades remain wide. Only actual
/// coefficient requests need a native grid. Missing mandatory fine precision
/// panics before the aggregate sample can be published.
/// Zero weights skip their coefficients, so this kernel does not validate hidden
/// domain errors. Child evaluation receives `signal`; rational integer work has
/// no local cancellation poll, coefficient-size cap, or total work budget.
fn linear_combination3(signal: &Option<Signal>, form: &LinearCombination3, p: Precision) -> BigInt {
    /// Approximate one computable coefficient times an exact rational weight at precision `p`.
    ///
    /// Use the weight's binary magnitude to request eight coefficient guard bits,
    /// then multiply by its signed numerator and divide by its positive denominator
    /// with the required binary shift. Power-of-two magnitudes need only a shift
    /// of the coefficient magnitude. Both paths truncate toward zero.
    /// A zero weight skips sampling; a zero coefficient sample already contributes
    /// within the term error allowance. Other weights retain their full signed binade.
    fn weighted(
        signal: &Option<Signal>,
        coefficient: &Computable,
        value: &Rational,
        p: i64,
    ) -> BigInt {
        let Some((msd, binary)) = value.wide_msd_exact_with_offset(0) else {
            return Zero::zero();
        };
        // Eight coefficient guard bits leave ample room for the rational
        // scale and the truncating integer division below.
        let coefficient_precision = product_child_precision(i128::from(p) - msd - 8);
        let approximation = coefficient.approx_signal(signal, coefficient_precision);
        if approximation.is_zero() {
            return approximation;
        }
        if binary {
            // The coefficient grid is at least eight bits finer after applying
            // the weight. Shift the magnitude so negative terms truncate toward zero.
            let discarded = i128::from(p) - i128::from(coefficient_precision) - msd;
            if discarded >= i128::from(approximation.bits()) {
                return BigInt::zero();
            }
            let (sign, magnitude) = approximation.into_parts();
            return BigInt::from_biguint(sign * value.sign(), magnitude >> discarded as u64);
        }
        let signed_numerator = BigInt::from_biguint(value.sign(), value.numerator().clone());
        let mut numerator = approximation * signed_numerator;
        let mut denominator = value.denominator().clone();
        let shift = i64::from(coefficient_precision) - p;
        if shift >= 0 {
            numerator <<= shift as u64;
        } else {
            denominator <<= shift.unsigned_abs();
        }
        numerator / BigInt::from(denominator)
    }

    // Compute each term four bits below the target. Even after the three
    // truncating rational scales, the final division by sixteen keeps the
    // aggregate absolute error below one target unit.
    let guard = 4;
    let precision = i64::from(p) - guard;
    let sum = weighted(signal, &form.coefficients[0], &form.values[0], precision)
        + weighted(signal, &form.coefficients[1], &form.values[1], precision)
        + weighted(signal, &form.coefficients[2], &form.values[2], precision);
    scale(sum, -guard)
}

/// Approximate `c^2` from one child sample rather than two product operands.
///
/// A certified zero sign short-circuits, but an inexact structural magnitude
/// hint is not used to choose working precision. Query the child's magnitude
/// at `(p >> 1) - 1`, sample at `p - msd - 3`, and rescale the integer square.
/// An absent magnitude or zero sample yields a zero approximation at this demand,
/// not an exact-zero proof. Querying the magnitude avoids compounding a binade
/// error across repeated squares.
///
/// Magnitude refinement and the child sample both receive `signal`.
/// This kernel has no separate stop poll or work limit. The child grid follows
/// `product_child_precision`; final rescaling uses the exponent of the actual sample.
fn square(signal: &Option<Signal>, c: &Computable, p: Precision) -> BigInt {
    // Square can reuse one approximation of the child. Constructors create this
    // node for repeated powers so multiplication does not duplicate child work.
    let half_prec = (p >> 1) - 1;
    let (sign, _) = c.planning_sign_and_msd();
    if sign == Some(Sign::NoSign) {
        return Zero::zero();
    }
    // A square's structural MSD estimate can be one binade low, and repeatedly
    // doubling that estimate compounds the error in power chains. Ask for the
    // child's certified/cached MSD here; exact bounds remain allocation-free,
    // while inexact square chains refine before choosing a working precision.
    let msd = match c.wide_msd(signal, half_prec) {
        None => {
            return Zero::zero();
        }
        Some(msd) => msd,
    };
    let prec = product_child_precision(i128::from(p) - msd - 3);

    let appr = c.approx_signal(signal, prec);

    if appr.sign() == Sign::NoSign {
        return Zero::zero();
    }

    let scale_digits = 2 * i64::from(prec) - i64::from(p);
    scale(&appr * &appr, scale_digits)
}

/// Approximate the exact rational `r` in units of `2^p` by integer division.
///
/// For negative `p`, shift the numerator by `-p` and truncate the quotient toward
/// zero. For nonnegative `p`, truncate to an integer first and then use `scale`
/// to round to the coarser binary grid, with ties toward positive infinity.
/// These stages satisfy the approximation role rather than promising a single
/// correctly rounded division of the original rational.
///
/// Fine-grid shifts use the unsigned precision magnitude, including at `i32::MIN`.
/// Shifts and division have no cancellation signal or local allocation budget.
fn ratio(r: &Rational, p: Precision) -> BigInt {
    // Exact rationals approximate by shifting the numerator/denominator ratio
    // directly; dyadic rationals make this path especially cheap.
    if p >= 0 {
        scale(r.shifted_big_integer(0), -p)
    } else {
        r.left_shifted_big_integer(p.unsigned_abs())
    }
}

/// Request two guard bits so the two child errors plus final rounding fit one parent unit.
/// A finer grid than the native precision type can represent panics before either sample.
pub(super) fn addition_child_precision(p: Precision) -> Precision {
    p.checked_sub(2)
        .expect("addition child precision outside i32")
}

/// Return the child grid for a binary offset and the binary scale to apply to its sample.
/// For a demand above the coarsest grid, sample there and round once more. Each
/// coarsening by at least one bit leaves at most half a unit of inherited error and
/// half a unit of rounding error. A demand below the finest grid panics.
/// The final correction lies between i32::MIN and zero for any two i32 inputs.
pub(super) fn offset_child_precision(p: Precision, offset: i32) -> (Precision, Precision) {
    if let Some(grid) = p.checked_sub(offset) {
        return (grid, 0);
    }
    assert!(offset < 0, "offset child precision below i32::MIN");
    let correction = i64::from(Precision::MAX) - (i64::from(p) - i64::from(offset));
    (Precision::MAX, correction as Precision)
}

/// Evaluate the retained binary scale `c * 2^n` at precision `p` by requesting `c` at `p - n`.
///
/// This transports the precision without materializing a power-of-two factor.
/// See `offset_child_precision` for rounding beyond the coarsest grid and the
/// fine-grid panic. The child receives the supplied signal and owns its work.
fn offset(signal: &Option<Signal>, c: &Computable, n: i32, p: Precision) -> BigInt {
    // x * 2^n at precision p is just x at precision p-n. This is why dyadic
    // scales are represented as Offset nodes instead of generic multiplication.
    let (grid, correction) = offset_child_precision(p, n);
    let sample = c.approx_signal(signal, grid);
    if correction == 0 { sample } else { scale(sample, correction) }
}

/// Least nonnegative exponent k for which `2^k > |n|`, including zero and signed endpoints.
fn bound_log2(n: i64) -> i32 {
    (u64::BITS - n.unsigned_abs().leading_zeros()) as i32
}

/// Choose a working grid for a series with an estimated `trunc(-p/2) + extra_terms` terms.
/// The accumulated rounding allowance uses twice that count and the kernel's additional
/// guard bits. Widen before negation and doubling. An unrepresentable grid panics
/// before it can wrap into a coarser precision in an optimized build.
fn series_working_precision(p: Precision, extra_terms: i32, guard_bits: i32) -> Precision {
    let terms = -i64::from(p) / 2 + i64::from(extra_terms);
    let working = i64::from(p) - i64::from(bound_log2(2 * terms)) - i64::from(guard_bits);
    Precision::try_from(working).expect("series working precision outside i32")
}
