/// Approximate exp(c) at binary precision p for a defined real operand.
/// Completed, uninterrupted evaluation with representable internal precisions
/// returns an integer a with |a*2^p-exp(c)| < 2^p. A sufficiently negative
/// precision -4 sample proves exp(c) < 2^p and permits a zero approximation
/// without replacing the strictly positive represented value. Its BigInt
/// threshold works at both i32 endpoints; that does not make every other
/// precision path endpoint-safe.
///
/// Otherwise require |c| < 9/16 (or a cached exact |c| < 1/2 proof) before the
/// small Taylor series and its coarse-zero shortcut. Larger arguments first
/// try ln(2) reduction, then binary scaling and repeated squares. The term-count
/// estimate sizes guard precision; it is not a loop or total-work budget.
/// Cancellation polls can return zero or a partial series sum, so this bare
/// integer is not a completion receipt. Precision arithmetic elsewhere is
/// unchecked, and fallback construction/evaluation has no total resource bound.
fn exp(signal: &Option<Signal>, c: &Computable, p: Precision) -> BigInt {
    if should_stop(signal) {
        return Zero::zero();
    }
    // Construction can defer range reduction, and bounded ln(2) correction
    // can fail. Serialized nodes also reach this boundary directly. Prove the
    // small-series domain before its coarse-zero shortcut or fixed error budget.
    let rough = (!c.exp_argument_is_known_small()).then(|| c.approx_signal(signal, -4));
    // |16*c - rough| < 1. If rough < 16*min(p,0), then c < min(p,0)
    // and 0 < exp(c) < 2^p, since e > 2. Answer this precision request
    // without constructing a magnitude-dependent nested square graph. The
    // represented exponential and its strict positive sign remain unchanged.
    // BigInt arithmetic also covers precision endpoints without overflow.
    if rough
        .as_ref()
        .is_some_and(|value| value < &(BigInt::from(p.min(0)) << 4))
    {
        return Zero::zero();
    }
    if let Some(rough) = rough.filter(|value| value.magnitude() > signed::EIGHT.magnitude()) {
        if should_stop(signal) {
            return Zero::zero();
        }
        if let Some(reduced) = c.reduced_exp(signal) {
            return reduced.approx_signal(signal, p);
        }
        if should_stop(signal) {
            return Zero::zero();
        }
        // |16*c - rough| < 1; with b = bits(|rough|), scaling by 2^(b-3)
        // puts |c| below 9/16. Reconstruct through the certified square kernel.
        let steps = i32::try_from(rough.magnitude().bits())
            .expect("exponential input magnitude fits precision")
            - 3;
        let mut reduced = c.clone().shift_left(-steps).exp();
        for _ in 0..steps {
            reduced = reduced.square();
        }
        return reduced.approx_signal(signal, p);
    }
    // Here |c| < 9/16 (or < 1/2 from exact cached facts), including the
    // one-unit rough-approximation error. In particular exp(c) < 2, so zero
    // satisfies the coarse request below.
    if p >= 1 {
        return Zero::zero();
    }

    //  Claim: each intermediate term is accurate
    //  to 2*2^calc_precision.
    //  Total rounding error in series computation is
    //  2*iterations_needed*2^calc_precision,
    //  exclusive of error in op.
    let calc_precision = series_working_precision(p, 2, 4); // for error in op, truncation.
    let op_prec = p - 3;

    let op_appr = c.approx_signal(signal, op_prec);

    // Error in argument results in error of < 3/8 ulp.
    // Sum of term eval. rounding error is < 1/16 ulp.
    // Series truncation error < 1/16 ulp.
    // Final rounding error is <= 1/2 ulp.
    // Thus final error is < 1 ulp.
    let scaled_1 = signed::ONE.deref() << calc_precision.unsigned_abs();

    // The loop compares borrowed magnitudes. Calling `abs()` here allocates a
    // fresh BigInt every term and shows up in cold transcendental benches.
    let max_trunc_error = BigUint::one()
        << usize::try_from(p - 4 - calc_precision).expect("truncation shift is nonnegative");
    let mut current_term = scaled_1.clone();
    let mut sum = scaled_1;
    let mut n: i32 = 0;

    while current_term.magnitude() > &max_trunc_error {
        if should_stop(signal) {
            break;
        }
        n += 1;
        current_term = scale(current_term * &op_appr, op_prec) / n;
        sum += &current_term;
    }

    scale(sum, calc_precision - p)
}

/// Approximate exp(c)-1 while retaining small residuals without subtracting rounded near-one values.
/// Assume c denotes a defined real. On completed evaluation with representable
/// internal precisions, the integer has error below one unit of 2^p.
/// At p >= 1 a retained nonpositive
/// sign, or a coarse upper-range proof, permits zero. Otherwise use a series
/// starting at c when the coarse sample establishes |c| < 9/16; larger
/// magnitudes fall back to an exact exp(c)-1 graph.
///
/// There is no initial stop poll: sign shortcuts may return immediately and
/// operand sampling may run before the series checks cancellation. A stopped
/// series can return a partial sum; publication belongs to the enclosing
/// approximation machinery. Guard precision is not a total-work bound, and
/// unchecked precision arithmetic does not support every i32 endpoint.
fn expm1(signal: &Option<Signal>, c: &Computable, p: Precision) -> BigInt {
    // For x <= 0, -1 < exp(x) - 1 <= 0. Use a retained sign proof without
    // evaluating the operand or walking its expression graph.
    if p >= 1
        && matches!(
            c.immediate_sign(),
            Some(crate::RealSign::Negative | crate::RealSign::Zero)
        )
    {
        return Zero::zero();
    }

    let low_prec = -4;
    let rough = c.approx_signal(signal, low_prec);
    // rough <= 8 proves c < 9/16, including the one-unit error. There is
    // no lower-bound requirement: exp(c) - 1 is always greater than -1.
    if p >= 1 && rough <= *signed::EIGHT {
        return Zero::zero();
    }
    if rough > *signed::EIGHT || rough < -signed::EIGHT.clone() {
        return c
            .clone()
            .exp()
            .add(Computable::one().negate())
            .approx_signal(signal, p);
    }

    let calc_precision = series_working_precision(p, 2, 4);
    let op_prec = p - 3;
    let op_appr = c.approx_signal(signal, op_prec);
    let max_trunc_error = BigUint::one()
        << usize::try_from(p - 4 - calc_precision).expect("truncation shift is nonnegative");
    let mut n: i32 = 1;
    let mut current_term = scale(op_appr.clone(), op_prec - calc_precision);
    let mut sum = current_term.clone();

    while current_term.magnitude() > &max_trunc_error {
        if should_stop(signal) {
            break;
        }
        n += 1;
        current_term = scale(current_term * &op_appr, op_prec) / n;
        sum += &current_term;
    }

    scale(sum, calc_precision - p)
}

/// Complete one square-root Newton step on nonnegative integer samples
/// when the square, sum and shifted numerator all fit in u128.
/// `previous` approximates the root at the coarser grid, `operand`
/// approximates its radicand at twice that precision, and `shift`
/// is the number of additional root bits requested. Preserve the
/// integer quotient before rounding its halving upward. A zero
/// divisor, negative sample or failed fit leaves the wide step to
/// the caller. No expression is evaluated here.
fn sqrt_newton_word(previous: &BigInt, operand: &BigInt, shift: u32) -> Option<u128> {
    let previous = previous.to_u128()?;
    let sum = previous.checked_mul(previous)?.checked_add(operand.to_u128()?)?;
    let numerator = crate::verified::word::checked_shift_left(sum, shift)?;
    Some(numerator.checked_div(previous)?.div_ceil(2))
}

/// Approximate the nonnegative square root of an admitted nonnegative real c.
/// On completed evaluation with representable internal precisions, the error
/// is below one unit of 2^p. A retained Square child uses |child.approx(p)|
/// directly, by the 1-Lipschitz absolute-value identity, without evaluating the
/// square. Otherwise obtain a magnitude from certified facts or a refined
/// nonzero sample and use coarse-zero bounds before choosing a numeric path.
///
/// Use an integer-root seed when the planned msd/2-p is at most 59, and recursive
/// Newton refinement above that threshold. The usual seed samples at 2*(p-4),
/// takes an integer square root and rounds off four guard bits. If that checked
/// precision calculation fails, use the older even-precision integer seed with
/// 150 extra operand bits. A nonnegative seed operand fitting u128
/// uses integer floor square root on that word. Each Newton step
/// independently tries a checked word numerator before wide division.
/// A wide numerator can still give a word-sized quotient. In that
/// case halve the nonnegative quotient in a word so the cached
/// result need not retain the allocation for a wider division.
/// Both routes preserve the same integer rounding operation.
/// The result-size estimate uses Rust's truncating msd/2, not a claim of an
/// exact square-root binade for negative odd exponents.
///
/// Magnitude discovery can precede the explicit stop poll; c.msd uses c's own
/// signal rather than the separate signal argument. That poll returns one as
/// an interruption placeholder, while other paths delegate cancellation to
/// children. No partial integer is a success receipt. Saturating/checked setup
/// does not protect every later precision expression, recursion or allocation;
/// negative raw radicands are not a typed domain error at this kernel boundary.
fn sqrt(signal: &Option<Signal>, c: &Computable, p: Precision) -> BigInt {
    // sqrt(x^2) is |x| even when x's sign is unresolved. Absolute value is
    // 1-Lipschitz, so applying it to one p-precision integer approximation
    // preserves the same one-unit error bound without evaluating x^2.
    if let Some(child) = c.square_operand() {
        return child.approx_signal(signal, p).abs();
    }

    // Use a request-sized integer sqrt for moderate precision and recursive
    // Newton refinement when the planned msd/2-p exceeds 59. Both paths use
    // integer arithmetic.
    let fp_prec: i32 = 59;
    let fp_op_prec: i32 = 150;

    let max_prec_needed = p.saturating_mul(2).saturating_sub(1);
    let (known_sign, planned_msd) = c.certified_sign_and_msd();
    if known_sign == Some(Sign::NoSign) {
        return Zero::zero();
    }
    let msd = match planned_msd {
        Some(Some(msd)) => msd,
        _ => match c.msd(max_prec_needed) {
            Some(msd) => msd,
            None => {
                let rough = c.approx_signal(signal, max_prec_needed);
                if rough.is_zero() {
                    return Zero::zero();
                }
                rough.magnitude().bits() as Precision - 1 + max_prec_needed
            }
        },
    };

    if msd <= max_prec_needed {
        return Zero::zero();
    }

    if should_stop(signal) {
        return signed::ONE.deref().clone();
    }

    let result_msd = msd / 2;
    let result_digits = result_msd - p;

    if result_digits > fp_prec {
        // Compute less precise approximation and use a Newton iter.
        let appr_digits = result_digits / 2 + 6;
        // This should be conservative.  Is fewer enough?
        let appr_prec = result_msd - appr_digits;

        let last_appr = sqrt(signal, c, appr_prec);
        let prod_prec = 2 * appr_prec;

        let op_appr = c.approx_signal(signal, prod_prec);

        // Compute (last_appr * last_appr + op_appr)/(2 * last_appr),
        // adjusting the scale before division and rounding the final halving.

        if let Ok(shift) = u32::try_from(appr_prec - p)
            && let Some(result) = sqrt_newton_word(&last_appr, &op_appr, shift)
        {
            return BigInt::from_biguint(Sign::Plus, super::node::grid_magnitude(result));
        }
        let prod_prec_scaled_numerator = (&last_appr * &last_appr) + op_appr;
        let scaled_numerator = scale(prod_prec_scaled_numerator, appr_prec - p);

        let shifted_result = scaled_numerator / last_appr;

        if let Some(word) = shifted_result.to_u128() {
            return BigInt::from_biguint(Sign::Plus, super::node::grid_magnitude(word.div_ceil(2)));
        }
        (shifted_result + signed::ONE.deref()) / signed::TWO.deref()
    } else {
        // If A approximates 2^(2*g)*x within one, then floor(sqrt(A))
        // approximates 2^g*sqrt(x) within two, including near zero. Four
        // guard bits and final rounding therefore give error below 5/8 ulp.
        // Size the integer root to this request. Retain the established seed
        // below if the precision arithmetic cannot represent this request.
        if let Some(op_prec) = p.checked_sub(4).and_then(|prec| prec.checked_mul(2)) {
            let scaled_bi_appr = c.approx_signal(signal, op_prec);
            if let Some(word) = scaled_bi_appr.to_u128() {
                // The root fits in 64 bits. Add half a grid unit
                // before dropping the four guard bits.
                let rounded = (word.isqrt() + 8) >> 4;
                return BigInt::from_biguint(Sign::Plus, super::node::grid_magnitude(rounded));
            }
            return scale(scaled_bi_appr.sqrt(), -4);
        }

        // Use an approximation from the Num crate
        // Make sure all precisions are even
        let op_prec = (msd - fp_op_prec) & !1;
        let working_prec = op_prec - fp_op_prec;

        let scaled_bi_appr = c.approx_signal(signal, op_prec) << fp_op_prec;

        let scaled_sqrt = scaled_bi_appr.sqrt();

        let shift_count = working_prec / 2 - p;
        shift(scaled_sqrt, shift_count)
    }
}

/// Approximate the nonnegative degree-th root of an admitted nonnegative radicand.
/// Assert degree in 3..=9 even in release builds; invalid degrees panic. For a
/// representable degree*(p-4), sample c at that precision. Samples at most one
/// permit zero; otherwise floor_root(A-1) and ceil_root(A+1) enclose the root
/// at the guarded scale. Round their midpoint after removing four guard bits
/// to achieve error below one unit of 2^p on completed evaluation.
///
/// If the precision product cannot be represented, delegate to exp(ln(c)/degree).
/// That fallback inherits logarithm's positive-domain requirement and the
/// callees' precision/resource limits; it is not a proof of total behavior at
/// extreme precisions. Negative odd roots belong to the checked Real symmetry
/// wrapper, not this nonnegative kernel. There are no explicit stop polls
/// around integer root/power arithmetic; child calls alone receive the signal,
/// and a returned integer does not certify completion.
fn nth_root(signal: &Option<Signal>, c: &Computable, degree: u32, p: Precision) -> BigInt {
    // The only construction and deserialization paths validate this range.
    // Retain a release-mode guard because approximation kernels are the final
    // trust boundary for an expression graph.
    assert!(
        (3..=Computable::MAX_DIRECT_NTH_ROOT_DEGREE).contains(&degree),
        "invalid direct nth-root degree {degree}"
    );

    // Let t = root(c, degree) * 2^-p and z = t * 2^GUARD_BITS. Asking the
    // child for precision degree * (p - GUARD_BITS) produces an integer A
    // within one of z^degree. Therefore floor_root(max(A - 1, 0)) and
    // ceil_root(A + 1) enclose z. An integer interval of width two crosses at
    // most two nonnegative perfect powers, so rounding its midpoint after the
    // guard-bit shift stays strictly within one unit of t.
    /// Extra root-result bits used to round the enclosing integer-root interval's midpoint.
    /// Child precision scales this guard by degree; it is not a work or memory budget.
    const GUARD_BITS: Precision = 4;
    let Some(child_precision) = p
        .checked_sub(GUARD_BITS)
        .and_then(|precision| precision.checked_mul(Precision::try_from(degree).ok()?))
    else {
        // The public bounded-degree constructor makes this reachable only for
        // an extreme precision request. Avoid wrapping this precision product
        // by delegating to exp/ln, which retains its own domain/resource limits.
        return c
            .clone()
            .ln()
            .multiply(Computable::rational(
                Rational::from_bigint_fraction(BigInt::one(), BigUint::from(degree)).unwrap(),
            ))
            .exp()
            .approx_signal(signal, p);
    };

    let approximation = c.approx_signal(signal, child_precision);
    if approximation <= BigInt::one() {
        return BigInt::zero();
    }

    let lower_power = approximation.magnitude() - BigUint::one();
    let upper_power = approximation.magnitude() + BigUint::one();
    let lower = lower_power.nth_root(degree);
    let mut upper = upper_power.nth_root(degree);
    if upper.pow(degree) < upper_power {
        upper += BigUint::one();
    }

    let rounding = BigUint::one() << usize::try_from(GUARD_BITS).unwrap();
    BigInt::from((lower + upper + rounding) >> usize::try_from(GUARD_BITS + 1).unwrap())
}
