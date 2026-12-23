//! Rounded MPFR points and exact GMP arithmetic used by the numeric API benchmarks.

use rug::ops::Pow;
use rug::{
    Float, Integer, Rational as GmpRational,
    float::{Constant, Round},
};

/// Default MPFR significand precision for ordinary fixtures and point results.
///
/// 128 significand bits differ from Hyperreal's absolute precision -128. Helpers
/// may inherit supplied Float precision, and elliptic/latitude references use
/// higher working precision; this is not a universal precision or work bound.
pub(crate) const GMP_PRECISION: u32 = 128;

/// Return sqrt(2) rounded at the default MPFR precision for Gaussian formulas.
pub(crate) fn gmp_sqrt_two() -> Float {
    Float::with_val(GMP_PRECISION, 2).sqrt()
}

/// Form rounded 2*pi and its square root at default precision; no directed enclosure is returned.
fn gmp_sqrt_two_pi() -> Float {
    let mut two_pi = Float::with_val(GMP_PRECISION, Constant::Pi);
    two_pi *= 2;
    two_pi.sqrt()
}

/// Evaluate the rounded point formula `exp(-x*x/2)/sqrt(2*pi)`.
///
/// The owned x operations inherit its precision; the denominator is built at the
/// default precision. Fixtures use 128 bits. No tail-error or finiteness check is made.
pub(crate) fn gmp_standard_normal_pdf(x: Float) -> Float {
    let mut exponent = x.clone() * &x;
    exponent /= -2;
    exponent.exp() / gmp_sqrt_two_pi()
}

/// Evaluate the rounded standard-normal CDF as `erfc(-x/sqrt(2))/2`.
///
/// The sqrt constant uses default precision; arithmetic inherits the owned input's
/// precision. This returns a point without a directed error or domain receipt.
pub(crate) fn gmp_standard_normal_cdf(x: Float) -> Float {
    let scaled = -x / gmp_sqrt_two();
    scaled.erfc() / 2
}

/// Round outward at both conversions, first to 53 MPFR bits and then to binary64.
/// A value beyond the finite binary64 range has no pair of finite bounds.
pub(crate) fn gmp_rational_f64_enclosure(value: &GmpRational) -> Option<[f64; 2]> {
    let (lower, _) = Float::with_val_round(53, value, Round::Down);
    let (upper, _) = Float::with_val_round(53, value, Round::Up);
    let lo = lower.to_f64_round(Round::Down);
    let hi = upper.to_f64_round(Round::Up);
    (lo.is_finite() && hi.is_finite()).then_some([lo, hi])
}

/// Return the binary64 conversion only if it equals the original rational exactly.
pub(crate) fn gmp_rational_exact_f64(value: &GmpRational) -> Option<f64> {
    let candidate = value.to_f64();
    (value == &candidate).then_some(candidate)
}

/// Return a finite binary64 only when it represents the input MPFR point exactly.
pub(crate) fn gmp_float_exact_f64(value: &Float) -> Option<f64> {
    let candidate = value.to_f64();
    (candidate.is_finite() && value == &candidate).then_some(candidate)
}

/// Replace the output with the primitive signed integer row on the same
/// positive ray. Multiply by the LCM of the positive GMP denominators,
/// then divide by the nonnegative GCD of the resulting numerators.
/// An all-zero row keeps every slot. Empty input clears the output.
/// The benchmark supplies reusable capacity. Vector and limb growth can
/// still allocate and this reference has no recoverable storage error.
pub(crate) fn gmp_write_primitive_ratio(values: &[GmpRational], output: &mut Vec<Integer>) {
    let mut scale = Integer::from(1);
    for value in values {
        scale.lcm_mut(value.denom());
    }
    output.clear();
    let mut content = Integer::new();
    for value in values {
        let mut component = Integer::from(&scale / value.denom());
        component *= value.numer();
        content.gcd_mut(&component);
        output.push(component);
    }
    if content > 1 {
        for component in output {
            *component /= &content;
        }
    }
}

/// Match the checked rational quotient's zero-divisor contract before invoking GMP.
pub(crate) fn gmp_checked_div(
    value: &GmpRational,
    divisor: &GmpRational,
) -> Result<GmpRational, hyperreal::Problem> {
    if divisor == &0 {
        Err(hyperreal::Problem::DivideByZero)
    } else {
        Ok(GmpRational::from(value / divisor))
    }
}

/// Evaluate sin(pi·x)/(pi·x) as a rounded point, with value one at either signed zero.
pub(crate) fn gmp_sinc_pi(x: Float) -> Float {
    if x.is_zero() {
        return Float::with_val(x.prec(), 1);
    }
    let pi = Float::with_val(x.prec(), Constant::Pi);
    x.clone().sin_pi() / (pi * x)
}

/// Evaluate (1−cos x)/x² as half the square of sin(x/2)/(x/2).
/// The half-angle identity avoids cancellation near zero on the benchmark domain.
pub(crate) fn gmp_cosc(mut x: Float) -> Float {
    if x.is_zero() {
        return Float::with_val(x.prec(), 0.5);
    }
    x /= 2;
    (x.clone().sin() / x).square() / 2
}

/// Evaluate the lower-tail inverse Mills ratio as density divided by cumulative probability.
/// The density and CDF inherit the input precision and use 128-bit constants.
/// Their quotient is a rounded point. Extreme tails may underflow.
pub(crate) fn gmp_normal_inverse_mills(x: Float) -> Float {
    gmp_standard_normal_pdf(x.clone()) / gmp_standard_normal_cdf(x)
}

/// A reduced ratio has disjoint numerator and denominator prime factors. Its signed
/// product is a perfect power exactly when one exponent works for the entire ratio.
/// The sign restricts negative inputs to odd exponents. GMP includes zero and ±1.
pub(crate) fn gmp_rational_is_perfect_power(value: &GmpRational) -> bool {
    Integer::from(value.numer() * value.denom()).is_perfect_power()
}

/// Sum the binomial tail for I_x(a,b) using exact integer coefficients and rounded
/// MPFR powers. Return None for zero shapes, degree a+b−1 exceeding u32, or x
/// outside `[0, 1]` (including NaN). Work grows with the number and size of terms.
pub(crate) fn gmp_regularized_beta_integer(a: u32, b: u32, x: Float) -> Option<Float> {
    if a == 0 || !(0..=1).contains(&x) {
        return None;
    }
    let n = a.checked_add(b.checked_sub(1)?)?;
    let one_minus_x = Float::with_val(x.prec(), 1) - &x;
    Some((a..=n).fold(Float::with_val(x.prec(), 0), |sum, k| {
        let coefficient = Integer::from(Integer::binomial_u(n, k));
        sum + x.clone().pow(k) * one_minus_x.clone().pow(n - k) * coefficient
    }))
}
