/// An unwrapped angle `pi_multiple * π + atan(tangent)` with an integral
/// number of quarter turns and a principal arctangent. Full turns matter
/// because subsequent halvings can make them visible in either coordinate.
/// This is a temporary proof for a trig leaf, never a replacement recipe.
#[derive(Clone)]
struct AtanRotation {
    /// Half the signed number of quarter turns, including every carry.
    pi_multiple: Rational,
    /// Tangent of the residual in (−π/2, π/2).
    tangent: Rational,
}

/// Compose principal arctangents without evaluating an inverse function.
/// The input graph must already denote defined reals. No stop signal is
/// polled and the local limits below do not bound total arithmetic cost.
impl AtanRotation {
    /// Aggregate bit lengths of the unsigned integer weights admitted
    /// after clearing powers of two. Each bit takes at most one doubling
    /// and one addition. Laurent recognition has its own depth/node caps.
    const MAX_WEIGHT_BITS: u64 = 256;

    /// Maximum descent for unary scale inspection and the Laurent reader.
    const MAX_DEPTH: usize = 64;

    /// For a single principal atan under binary shifts and negations,
    /// determine the weight width before either Laurent projection can
    /// allocate a power of two. A net shift s needs s+1 weight bits when
    /// nonnegative, or −s halvings otherwise. Sum in i64 so opposite
    /// extreme shifts can cancel. The 64-level scan fits in i64.
    ///
    /// Return a temporary reduced argument only for nested shifts. Leave
    /// products and sums to [`ScaledAngle`] and the ordinary readers, since
    /// their coefficients can cancel. This is a local check on a single atom.
    fn bounded_argument(argument: &Computable) -> Option<std::borrow::Cow<'_, Computable>> {
        use std::borrow::Cow;
        let mut child = argument;
        let mut shift = 0_i64;
        let mut negative = false;
        let mut offsets = 0;
        for _ in 0..Self::MAX_DEPTH {
            match &child.internal.approximation {
                Approximation::Negate(inner) => {
                    negative = !negative;
                    child = inner;
                }
                Approximation::Offset(inner, exponent) => {
                    offsets += 1;
                    shift += i64::from(*exponent);
                    child = inner;
                }
                Approximation::AtanRational(_)
                | Approximation::IntegralAtan(_)
                | Approximation::PrescaledAtan(_)
                | Approximation::AtanDeferred(_) => {
                    if shift < -(RADICAL_TOWER_MAX_GENERATORS as i64)
                        || shift >= Self::MAX_WEIGHT_BITS as i64
                    {
                        return None;
                    }
                    if offsets < 2 {
                        return Some(Cow::Borrowed(argument));
                    }
                    let scaled = child.clone().shift_left(i32::try_from(shift).ok()?);
                    return Some(Cow::Owned(if negative { scaled.negate() } else { scaled }));
                }
                _ => return Some(Cow::Borrowed(argument)),
            }
        }
        // Neither angle reader reaches a leaf beyond this depth.
        None
    }

    /// Keep every selected tangent within the tower's rational leaf limit.
    /// This checks canonical widths after arithmetic. Intermediate products,
    /// normalization and the integral turn count have separate costs.
    fn checked(pi: Rational, tangent: Rational) -> Option<Self> {
        let tangent = tangent.canonicalized_ref();
        (tangent.numerator().bits() + tangent.denominator().bits()
            <= RADICAL_TOWER_MAX_COEFFICIENT_BITS)
            .then(|| Self {
                pi_multiple: pi,
                tangent: tangent.clone(),
            })
    }

    /// Add two unwrapped angles. The product (1 + ia)(1 + ib) gives
    /// the direction of the sum of their residuals in (−π, π). For a
    /// nonpositive real part the imaginary part cannot vanish. Rotate
    /// back by its signed quarter turn before dividing, including at a
    /// vertical direction. This keeps the new residual strictly principal.
    fn add(&self, other: &Self) -> Option<Self> {
        let one = Rational::one();
        let (x, y) =
            Rational::complex_product_components([&one, &self.tangent], [&one, &other.tangent]);
        let pi = &self.pi_multiple + &other.pi_multiple;
        if x.sign() == Sign::Plus {
            Self::checked(pi, y.checked_div(&x).ok()?)
        } else {
            let turn = if y.sign() == Sign::Minus { -1 } else { 1 };
            let pi = pi + Rational::fraction(turn, 2).expect("two is nonzero");
            Self::checked(pi, -x.checked_div(&y).ok()?)
        }
    }

    /// Clear a common power of two in a rational quarter-turn and atan sum.
    /// Require a nonempty list of retained atan terms, no rational offset,
    /// no radicals and no other π powers. Merge different atan recipes with
    /// structurally equal operands before checking for dyadic weights.
    ///
    /// Return the rotation and number of halvings. Decline unsupported
    /// syntax, unrecognized rational operands or oversized coefficients.
    /// Binary accumulation avoids expanding large multiplicities into a list.
    fn from_angle(argument: &Computable) -> Option<(Self, u64)> {
        if !argument.internal.contains_inverse_trig_or_pi() {
            return None;
        }
        let mut polynomial = argument.pi_laurent_polynomial(Self::MAX_DEPTH)?;
        let pi = if matches!(polynomial.terms.last(), Some((1, _))) {
            let (_, coefficient) = polynomial.terms.pop()?;
            if !coefficient.radicals.is_empty() || !coefficient.atoms.is_empty() {
                return None;
            }
            coefficient.rational
        } else {
            Rational::zero()
        };
        let (0, coefficient) = polynomial.terms.pop()? else {
            return None;
        };
        if !polynomial.terms.is_empty()
            || !coefficient.radicals.is_empty()
            || !coefficient.rational.is_zero()
        {
            return None;
        }
        // The keys here are operands of atan, not the original graph
        // nodes. A single key needs no merging or additional vector.
        let mut terms = coefficient;
        if let [(atom, _)] = terms.atoms.as_mut_slice() {
            *atom = atom.atan_argument()?;
        } else {
            for (atom, weight) in std::mem::take(&mut terms.atoms) {
                terms.insert_atom(atom.atan_argument()?, weight);
            }
        }
        Self::from_terms(pi, terms)
    }

    /// Compose grouped atan operands after either Laurent or sparse
    /// linear projection. The π coefficient may differ by an even integer
    /// in the original angle, before clearing its dyadic denominator.
    fn from_terms(pi: Rational, terms: RadicalCoefficient) -> Option<(Self, u64)> {
        let mut depth = pi.dyadic_denominator_shift()?.saturating_sub(1);
        for (_, weight) in &terms.atoms {
            depth = depth.max(weight.dyadic_denominator_shift()?);
        }
        if depth > RADICAL_TOWER_MAX_GENERATORS as u64 {
            return None;
        }
        let scale = Rational::new(1 << depth);
        let mut remaining = Self::MAX_WEIGHT_BITS;
        let mut sum: Option<Self> = None;
        for (operand, weight) in terms.atoms {
            let weight = weight * &scale;
            let magnitude = weight.integer_magnitude()?;
            remaining = remaining.checked_sub(magnitude.bits())?;
            let q = operand.exact_rational()?;
            let signed = if weight.sign() == Sign::Minus { -q } else { q };
            let mut power = Self::checked(Rational::zero(), signed)?;
            for bit in 0..magnitude.bits() {
                if bit != 0 {
                    power = power.add(&power)?;
                }
                if magnitude.bit(bit) {
                    sum = Some(match sum {
                        None => power.clone(),
                        Some(total) => total.add(&power)?,
                    });
                }
            }
        }
        let mut rotation = sum?;
        rotation.pi_multiple = rotation.pi_multiple + pi * scale;
        Some((rotation, depth))
    }
}
