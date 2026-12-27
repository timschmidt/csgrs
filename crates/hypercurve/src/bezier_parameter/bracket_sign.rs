//! Sign enclosures for one ascending power row over successive parameter brackets.
//!
//! A strict sign on the whole bracket proves the sign at any selected root
//! inside it. Failure to separate leaves the root and its proof untouched.
//! Only the coefficient scale and row capacities survive a change of bracket.

use super::*;
use crate::policy::{check_curve_work, curve_result_with_work};
use crate::storage::{require_slots, workspace};

/// Proof-local storage for a fixed polynomial. Integer conversion is lazy
/// so a midpoint root or a scalar parameter need not allocate any rows.
/// The three linear rows exclude storage within arbitrary-precision scalars.
pub(super) struct BracketSign<'a> {
    /// Authoritative coefficients, including any zero high powers.
    coefficients: &'a [Real],
    /// Signed integers under one positive coefficient scale. Empty until
    /// a nonempty rational polynomial has been converted completely.
    scaled: Vec<BigInt>,
    /// Current power of the homogeneous denominator in ascending order.
    power: Vec<BigInt>,
    /// Current homogeneous Horner row, overwritten for each new bracket.
    value: Vec<BigInt>,
}

/// Two endpoints p/q and r/q. The denominator q is strictly positive.
/// Equal and descending endpoints are valid.
struct IntegerBracket {
    /// Signed numerator p of the first endpoint.
    start: BigInt,
    /// Signed numerator r of the second endpoint.
    end: BigInt,
    /// Common positive endpoint denominator q.
    scale: BigInt,
}

/// Multiply by a known positive multiple of the canonical denominator.
/// Keeping the common content avoids a second normalization of a sign test.
fn scaled_integer(value: &HyperRational, scale: &BigUint) -> BigInt {
    let magnitude = BigInt::from(value.numerator() * (scale / value.denominator()));
    if value.is_negative() {
        -magnitude
    } else {
        magnitude
    }
}

impl IntegerBracket {
    /// Clear both endpoint denominators together. An endpoint without a
    /// rational representation requires the general exact basis change.
    fn new(lower: &Real, upper: &Real) -> Option<Self> {
        let (lower, upper) = (lower.exact_rational_ref()?, upper.exact_rational_ref()?);
        let scale = lower.denominator().lcm(upper.denominator());
        Some(Self {
            start: scaled_integer(lower, &scale),
            end: scaled_integer(upper, &scale),
            scale: BigInt::from(scale),
        })
    }

    /// Enclose a nonempty polynomial by interval Horner. Given coefficients
    /// D cᵢ of nominal degree n, the bounds after step i are D q^(n−i)
    /// times the rational bounds. All four products matter across zero.
    /// A bound touching zero cannot certify a strict sign.
    fn horner_sign(&self, coefficients: &[BigInt]) -> CurveResult<Option<RealSign>> {
        let (leading, rest) = coefficients
            .split_last()
            .expect("nonempty scaled polynomial");
        let (mut low, mut high) = (leading.clone(), leading.clone());
        let mut power = BigInt::one();
        for coefficient in rest.iter().rev() {
            check_curve_work()?;
            power *= &self.scale;
            let products = [
                &low * &self.start,
                &low * &self.end,
                &high * &self.start,
                &high * &self.end,
            ];
            let term = coefficient * &power;
            low = products.iter().min().expect("four products") + &term;
            high = products.iter().max().expect("four products") + &term;
        }
        Ok(strict_common_sign(&[low, high]))
    }
}

impl<'a> BracketSign<'a> {
    /// Borrow a polynomial for this proof only. No sign or bracket is cached.
    pub(super) fn new(coefficients: &'a [Real]) -> Self {
        Self {
            coefficients,
            scaled: Vec::new(),
            power: Vec::new(),
            value: Vec::new(),
        }
    }

    /// Evaluate a scalar witness directly, including an exact zero. A
    /// nonscalar parameter requires a strict sign over its isolator.
    pub(super) fn at_parameter(
        &mut self,
        parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Option<RealSign>> {
        if let Some(value) = parameter.scalar() {
            return curve_result_with_work(|| {
                Ok(real_sign(
                    &Real::eval_poly(self.coefficients, value),
                    policy,
                ))
            });
        }
        let BezierParameter2::Algebraic(parameter) = parameter else {
            unreachable!("an exact parameter always has a scalar view");
        };
        self.on_interval(
            parameter.interval().start(),
            parameter.interval().end(),
            policy,
        )
    }

    /// Try the cheaper Horner bounds first. Only inconclusive bounds
    /// require the integer Bernstein test. Mixed representations use
    /// exact affine restriction and the supplied sign policy. A storage
    /// or work refusal stops the proof before another route can run.
    pub(super) fn on_interval(
        &mut self,
        lower: &Real,
        upper: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Option<RealSign>> {
        curve_result_with_work(|| {
            if self.coefficients.is_empty() {
                return Ok(None);
            }
            if let Some(bracket) = IntegerBracket::new(lower, upper)
                && self.prepare()?
            {
                if let Some(sign) = bracket.horner_sign(&self.scaled)? {
                    return Ok(Some(sign));
                }
                return self.bernstein_sign(&bracket);
            }
            univariate_unit_interval_strict_bernstein_sign(
                &polynomial_restrict_to_interval(self.coefficients, lower, upper)?,
                policy,
            )
        })
    }

    /// Clear denominators once for a nonempty row, preserving every sign
    /// and degree slot. A nonrational coefficient declines this route.
    /// Publish the integer row only after all entries have been written.
    fn prepare(&mut self) -> CurveResult<bool> {
        if !self.scaled.is_empty() {
            return Ok(true);
        }
        if self
            .coefficients
            .iter()
            .any(|c| c.exact_rational_ref().is_none())
        {
            return Ok(false);
        }
        let rationals = self
            .coefficients
            .iter()
            .map(|c| c.exact_rational_ref().expect("verified rational row"));
        let mut common = BigUint::one();
        for value in rationals.clone() {
            check_curve_work()?;
            if !value.denominator().is_one() {
                common = common.lcm(value.denominator());
            }
        }
        let mut scaled = require_slots(workspace(self.coefficients.len()))?;
        for value in rationals {
            check_curve_work()?;
            scaled.push(scaled_integer(value, &common));
        }
        self.scaled = scaled;
        Ok(true)
    }

    /// Compute the signs of the degree-n Bernstein controls bₖ on the
    /// bracket. The coefficient of xᵏ in
    /// `Σ (D cᵢ) (p + r x)^i (q + q x)^(n−i)` is
    /// `D q^n binom(n,k) bₖ`. The factor is positive even on reversal.
    /// At step m the two rows hold the current homogeneous polynomial
    /// and (q + q x)^m. Each step reads the previous row from low powers
    /// to high, carrying the contribution to the next power. This takes
    /// quadratic integer work and linear slots. Check work between steps.
    fn bernstein_sign(&mut self, bracket: &IntegerBracket) -> CurveResult<Option<RealSign>> {
        let (leading, rest) = self
            .scaled
            .split_last()
            .expect("prepared nonempty polynomial");
        if self.power.is_empty() {
            let power = require_slots(workspace(self.scaled.len()))?;
            self.value = require_slots(workspace(self.scaled.len()))?;
            self.power = power;
        }
        self.power.clear();
        self.value.clear();
        self.power.push(BigInt::one());
        self.value.push(leading.clone());
        for coefficient in rest.iter().rev() {
            check_curve_work()?;
            let mut carry = BigInt::zero();
            for entry in &mut self.power {
                let next = &*entry * &bracket.scale;
                *entry = carry + &next;
                carry = next;
            }
            self.power.push(carry);

            let mut carry = BigInt::zero();
            for entry in &mut self.value {
                let next = &*entry * &bracket.end;
                *entry = carry + &*entry * &bracket.start;
                carry = next;
            }
            self.value.push(carry);
            if !coefficient.is_zero() {
                for (entry, power) in self.value.iter_mut().zip(&self.power) {
                    *entry += coefficient * power;
                }
            }
        }
        Ok(strict_common_sign(&self.value))
    }
}

/// The sign shared by every entry, or `None` when an entry is zero or the
/// signs differ.
fn strict_common_sign(values: &[num::BigInt]) -> Option<RealSign> {
    use num::Signed;
    let mut strict_sign = None;
    for entry in values {
        let sign = if entry.is_positive() {
            RealSign::Positive
        } else if entry.is_negative() {
            RealSign::Negative
        } else {
            return None;
        };
        match strict_sign {
            Some(previous) if previous != sign => return None,
            Some(_) => {}
            None => strict_sign = Some(sign),
        }
    }
    strict_sign
}

#[cfg(test)]
mod rational_bernstein_sign_regression;
