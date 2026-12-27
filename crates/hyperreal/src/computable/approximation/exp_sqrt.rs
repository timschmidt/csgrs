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
/// Poll before sampling and after operand reads. Use the caller's signal
/// for reduction and repeated squaring. An interrupted zero cannot certify
/// the value. A series grid outside i32 panics on a running request, and
/// fallback construction and evaluation have no total resource bound.
fn exp(signal: &Option<Signal>, c: &Computable, p: Precision) -> BigInt {
    if should_stop(signal) {
        return Zero::zero();
    }
    // Construction can defer range reduction, and bounded ln(2) correction
    // can fail. Serialized nodes also reach this boundary directly. Prove the
    // small-series domain before its coarse-zero shortcut or fixed error budget.
    let rough = (!c.exp_argument_is_known_small()).then(|| c.approx_signal(signal, -4));
    if should_stop(signal) {
        return Zero::zero();
    }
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
        let mut reduced = c.clone().shift_left(-steps).plan_exp(signal);
        for _ in 0..steps {
            if should_stop(signal) {
                return Zero::zero();
            }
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
    if should_stop(signal) {
        return Zero::zero();
    }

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
            return Zero::zero();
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
/// Poll before sampling and after operand reads. Plan the fallback with
/// the evaluator's signal. An interrupted zero carries no error bound.
/// Keep the signal asserted until the enclosing cache writer has returned.
/// A running series request can panic if its guard grid falls outside i32.
/// Guard precision does not bound total work.
fn expm1(signal: &Option<Signal>, c: &Computable, p: Precision) -> BigInt {
    if should_stop(signal) {
        return Zero::zero();
    }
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

    let rough = c.approx_signal(signal, -4);
    if should_stop(signal) {
        return Zero::zero();
    }
    // rough <= 8 proves c < 9/16, including the one-unit error. There is
    // no lower-bound requirement: exp(c) - 1 is always greater than -1.
    if p >= 1 && rough <= *signed::EIGHT {
        return Zero::zero();
    }
    if rough > *signed::EIGHT || rough < -signed::EIGHT.clone() {
        let exponential = c.clone().plan_exp(signal);
        if should_stop(signal) {
            return Zero::zero();
        }
        return exponential
            .add(Computable::one().negate())
            .approx_signal(signal, p);
    }

    let calc_precision = series_working_precision(p, 2, 4);
    let op_prec = p - 3;
    let op_appr = c.approx_signal(signal, op_prec);
    if should_stop(signal) {
        return Zero::zero();
    }
    let max_trunc_error = BigUint::one()
        << usize::try_from(p - 4 - calc_precision).expect("truncation shift is nonnegative");
    let mut n: i32 = 1;
    let mut current_term = scale(op_appr.clone(), op_prec - calc_precision);
    let mut sum = current_term.clone();

    while current_term.magnitude() > &max_trunc_error {
        if should_stop(signal) {
            return Zero::zero();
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

/// Recover an integer root without guard bits when the usual working
/// grid is unavailable. For d in 2..=9 let x = c * 2^(-d*p). Given
/// a nonnegative integer A with |A - x| < 1, set m = floor(root_d(A)).
/// Then x < A + 1 <= (m + 1)^d. For m >= 1, x > A - 1 >= (m - 1)^d.
/// Thus m differs from root_d(x) by less than one unit, including
/// when m is zero. A missing grid leaves the choice to the caller.
/// A stopped sample is not a certificate. Integer rooting can allocate.
fn root_on_output_grid(
    signal: &Option<Signal>,
    c: &Computable,
    degree: u32,
    p: Precision,
) -> Option<BigInt> {
    let sample = c.root_grid_sample(signal, degree, p)?;
    if should_stop(signal) {
        return Some(BigInt::zero());
    }
    Some(sample.nth_root(degree))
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
/// takes an integer square root and rounds off four guard bits. A
/// nonnegative seed operand fitting u128 uses integer floor square root
/// on that word. Each Newton step independently tries a checked word
/// numerator before wide division. A wide numerator can still yield
/// a word quotient. Halving that quotient in a word preserves rounding
/// without retaining excess division capacity in the cache.
///
/// Keep sampled exponents and planning arithmetic wide. Truncation of
/// msd/2 is a size estimate, not an exact root binade for negative odd
/// exponents. If a probe, seed or Newton grid falls outside the native
/// range, sample the radicand on the squared output grid instead. A
/// residual demand below i32::MIN after offset transport panics.
///
/// Magnitude probes and numerical children use the caller's signal.
/// A stop can return an incomplete integer. The polls do not interrupt
/// individual big-integer operations or bound allocation or total work.
/// Negative raw radicands are outside this kernel's domain.
fn sqrt(signal: &Option<Signal>, c: &Computable, p: Precision) -> BigInt {
    if should_stop(signal) {
        return signed::ONE.deref().clone();
    }
    // sqrt(x^2) is |x| even when x's sign is unresolved. Absolute value is
    // 1-Lipschitz, so applying it to one p-precision integer approximation
    // preserves the same one-unit error bound without evaluating x^2.
    if let Some(child) = c.square_operand() {
        return child.approx_signal(signal, p).abs();
    }

    let direct = || {
        root_on_output_grid(signal, c, 2, p)
            .expect("square-root radicand grid outside the available range")
    };
    let cutoff = 2 * i128::from(p) - 1;
    let (known_sign, planned_msd) = c.certified_sign_and_msd();
    if known_sign == Some(Sign::NoSign) {
        return Zero::zero();
    }
    let msd = if let Some(Some(msd)) = planned_msd {
        i128::from(msd)
    } else {
        let Ok(probe) = Precision::try_from(cutoff) else {
            return direct();
        };
        if let Some(msd) = c.wide_msd(signal, probe) {
            msd
        } else {
            if should_stop(signal) {
                return signed::ONE.deref().clone();
            }
            let rough = c.approx_signal(signal, probe);
            if rough.is_zero() {
                return Zero::zero();
            }
            msd_from_appr(probe, &rough)
        }
    };

    if msd <= cutoff {
        return Zero::zero();
    }
    if should_stop(signal) {
        return signed::ONE.deref().clone();
    }

    let result_msd = msd / 2;
    let result_digits = result_msd - i128::from(p);
    if result_digits > 59 {
        // Check both grids before starting the recursive evaluation.
        let coarse = result_msd - (result_digits / 2 + 6);
        let Ok(prod_prec) = Precision::try_from(2 * coarse) else {
            return direct();
        };
        let appr_prec = prod_prec / 2;
        let last_appr = sqrt(signal, c, appr_prec);
        if should_stop(signal) {
            return signed::ONE.deref().clone();
        }
        let op_appr = c.approx_signal(signal, prod_prec);
        if should_stop(signal) {
            return signed::ONE.deref().clone();
        }

        // Compute (last_appr * last_appr + op_appr)/(2 * last_appr),
        // adjusting the scale before division and rounding the final halving.

        // For more than 59 digits the coarse request is strictly above p.
        let shift = appr_prec.abs_diff(p);
        if let Some(result) = sqrt_newton_word(&last_appr, &op_appr, shift) {
            return BigInt::from_biguint(Sign::Plus, super::node::grid_magnitude(result));
        }
        let prod_prec_scaled_numerator = (&last_appr * &last_appr) + op_appr;
        let scaled_numerator = scale(prod_prec_scaled_numerator, shift);
        if should_stop(signal) {
            return signed::ONE.deref().clone();
        }

        let shifted_result = scaled_numerator / last_appr;

        if let Some(word) = shifted_result.to_u128() {
            return BigInt::from_biguint(Sign::Plus, super::node::grid_magnitude(word.div_ceil(2)));
        }
        (shifted_result + signed::ONE.deref()) / signed::TWO.deref()
    } else {
        // If A approximates 2^(2*g)*x within one, then floor(sqrt(A))
        // approximates 2^g*sqrt(x) within two, including near zero. Four
        // guard bits and final rounding therefore give error below 5/8 ulp.
        let Ok(op_prec) = Precision::try_from(2 * (i64::from(p) - 4)) else {
            return direct();
        };
        let sample = c.approx_signal(signal, op_prec);
        if should_stop(signal) {
            return signed::ONE.deref().clone();
        }
        if let Some(word) = sample.to_u128() {
            // The root fits in 64 bits. Round off the four guard bits.
            let rounded = (word.isqrt() + 8) >> 4;
            return BigInt::from_biguint(Sign::Plus, super::node::grid_magnitude(rounded));
        }
        scale(sample.sqrt(), -4)
    }
}

/// Approximate the nonnegative degree-th root of an admitted nonnegative radicand.
/// Assert degree in 3..=9 even in release builds; invalid degrees panic. For a
/// representable degree*(p-4), sample c at that precision. Samples at most one
/// permit zero; otherwise floor_root(A-1) and ceil_root(A+1) enclose the root
/// at the guarded scale. Round their midpoint after removing four guard bits
/// to achieve error below one unit of 2^p on completed evaluation.
///
/// If the guarded product falls outside the precision range, use a
/// proved zero or transport offsets to sample the unguarded power
/// directly. Only a remaining unavailable grid uses exp(ln(c)/degree).
/// That route requires a positive child and inherits the logarithm's
/// precision and work limits. Negative odd roots belong to Real's sign
/// symmetry. Stop polls cannot interrupt a single integer operation.
/// An interrupted integer carries no completion status.
fn nth_root(signal: &Option<Signal>, c: &Computable, degree: u32, p: Precision) -> BigInt {
    // The only construction and deserialization paths validate this range.
    // Retain a release-mode guard because approximation kernels are the final
    // trust boundary for an expression graph.
    assert!(
        (3..=Computable::MAX_DIRECT_NTH_ROOT_DEGREE).contains(&degree),
        "invalid direct nth-root degree {degree}"
    );

    if should_stop(signal) {
        return BigInt::zero();
    }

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
        if c.certified_sign_and_msd().0 == Some(Sign::NoSign) {
            return BigInt::zero();
        }
        if let Some(root) = root_on_output_grid(signal, c, degree, p) {
            return root;
        }
        // A finer untransportable demand can still have a symbolic
        // logarithmic reduction. Retain that route for positive inputs.
        return c
            .clone()
            .ln()
            .multiply(Computable::rational(
                Rational::from_bigint_fraction(BigInt::one(), BigUint::from(degree)).unwrap(),
            ))
            .plan_exp(signal)
            .approx_signal(signal, p);
    };

    let approximation = c.approx_signal(signal, child_precision);
    if should_stop(signal) || approximation <= BigInt::one() {
        return BigInt::zero();
    }

    let lower_power = approximation.magnitude() - BigUint::one();
    let upper_power = approximation.magnitude() + BigUint::one();
    let lower = lower_power.nth_root(degree);
    if should_stop(signal) {
        return BigInt::zero();
    }
    let mut upper = upper_power.nth_root(degree);
    if upper.pow(degree) < upper_power {
        upper += BigUint::one();
    }

    let rounding = BigUint::one() << usize::try_from(GUARD_BITS).unwrap();
    BigInt::from((lower + upper + rounding) >> usize::try_from(GUARD_BITS + 1).unwrap())
}
