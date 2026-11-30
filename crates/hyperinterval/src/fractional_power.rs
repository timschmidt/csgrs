//! Real rational powers from exact integer relations and sign monotonicity.
use crate::{
    DomainCoverage, DyadicBudget, DyadicInterval, ExtendedInterval, ExtendedIntervalView as View,
    IntervalError, IntervalSet2, RangeEnclosure, SignSet,
};
use num_bigint::{BigInt, BigUint};
use num_integer::Integer;
use num_traits::{One, Pow, Signed, ToPrimitive, Zero};
/// One connected dyadic component with finite or unbounded ends.
type Extended = ExtendedInterval<DyadicInterval>;
/// Closed grid enclosure of the defined image together with its source-domain coverage.
type Image = RangeEnclosure<IntervalSet2<DyadicInterval>>;

/// Endpoint of a sign branch. Its magnitude is evaluated before the image sign is applied.
#[derive(Clone, Copy)]
enum End<'a> {
    /// Unbounded magnitude approached along the branch.
    Infinity,
    /// Finite magnitude `|n| * 2^e / d` read from the source or its exact canonical coefficients.
    Finite(
        /// Numerator whose absolute value supplies the endpoint magnitude.
        &'a BigInt,
        /// Positive denominator, one for dyadic sources.
        &'a BigInt,
        /// Binary exponent of the source grid.
        i32,
    ),
}
/// Reduced nonzero exponent used after empty and constant images have been handled.
struct Power {
    /// Absolute numerator. Its parity selects the image sign of admitted negative bases.
    numerator: BigUint,
    /// Positive denominator. Odd values admit the negative half-line.
    denominator: BigUint,
    /// Whether to invert the magnitude and exclude zero from the domain.
    negative: bool,
}
impl Power {
    /// Charge for reducing two nonzero integers, then separate their magnitude ratio and sign.
    fn new(n: &BigInt, d: &BigInt, budget: &mut DyadicBudget) -> Result<Self, IntervalError> {
        let bits = n.bits().max(d.bits()).max(1);
        budget.reserve(bits, bits.saturating_mul(2).saturating_add(5), true)?;
        let gcd = n.magnitude().gcd(d.magnitude());
        Ok(Self {
            numerator: n.magnitude() / &gcd,
            denominator: d.magnitude() / gcd,
            negative: n.is_negative() != d.is_negative(),
        })
    }
}
impl DyadicInterval {
    /// Tight closed outward image of the real power `x^(numerator/denominator)`.
    ///
    /// Both exponent integers may have arbitrary finite size. A zero denominator
    /// returns ContainsZero, including for empty sources. The exponent is reduced
    /// before branch selection. Odd denominators admit negative bases; even ones
    /// exclude them. Negative exponents exclude zero. Excluded source members
    /// report Partial, and no defined member returns EmptyDomain. Empty returns
    /// empty/Complete; exponent zero maps all real members, including zero, to one.
    ///
    /// Each finite bound rounds outward to a multiple of `2^precision`. For
    /// example, exponent zero on a nonempty source gives `[0, 16]` at precision 4.
    /// Normalization can store exact grid points with a coarser exponent.
    /// Above the stored exponent ceiling an exact dyadic point can retain the
    /// excess power of two in its mantissa. The result has at most two closed
    /// components. Rounding or closure may join the sides of a pole or include
    /// an unattained zero. Unbounded ends represent limits.
    ///
    /// The supplied [`DyadicBudget`] charges coefficient sizes and arithmetic
    /// stages. Extreme powers can exhaust either allowance, or exceed the
    /// representable shift width. Each failure returns an [`IntervalError`].
    pub fn pow_rational(
        &self,
        numerator: &BigInt,
        denominator: &BigInt,
        precision: i32,
        budget: &mut DyadicBudget,
    ) -> Result<Image, IntervalError> {
        if let Some(result) = trivial(self.signs(), numerator, denominator, precision, budget)? {
            return Ok(result);
        }
        let (a, b, e) = self.bounds().expect("nonempty source");
        budget.reserve(1, 1, false)?;
        let one = BigInt::one();
        image(
            End::Finite(a, &one, e),
            End::Finite(b, &one, e),
            self.signs(),
            &Power::new(numerator, denominator, budget)?,
            precision,
            budget,
        )
    }
}
impl Extended {
    /// Real rational power with the same domain and grid contract as
    /// [`DyadicInterval::pow_rational`], including infinite-end limits.
    pub fn pow_rational(
        &self,
        numerator: &BigInt,
        denominator: &BigInt,
        precision: i32,
        budget: &mut DyadicBudget,
    ) -> Result<Image, IntervalError> {
        if let Some(result) = trivial(self.signs(), numerator, denominator, precision, budget)? {
            return Ok(result);
        }
        budget.reserve(1, 1, false)?;
        let one = BigInt::one();
        let (a, b) = match self.view() {
            View::Empty => unreachable!("handled by trivial"),
            View::Entire => (End::Infinity, End::Infinity),
            View::Finite(x) => {
                let (a, b, e) = x.bounds().expect("nonempty source");
                (End::Finite(a, &one, e), End::Finite(b, &one, e))
            }
            View::Below(x) => {
                let (b, _, e) = x.bounds().expect("singleton bound");
                (End::Infinity, End::Finite(b, &one, e))
            }
            View::Above(x) => {
                let (a, _, e) = x.bounds().expect("singleton bound");
                (End::Finite(a, &one, e), End::Infinity)
            }
        };
        image(
            a,
            b,
            self.signs(),
            &Power::new(numerator, denominator, budget)?,
            precision,
            budget,
        )
    }
}
#[cfg(feature = "rational")]
impl crate::RationalInterval {
    /// Real rational power retaining exact rational endpoints through root
    /// isolation. Requires rational+dyadic; see [`DyadicInterval::pow_rational`]
    /// for branch, pole, empty, domain-coverage and shared-budget semantics.
    /// Before accessing canonical coefficients, each endpoint that may need
    /// reduction reserves three quadratic stages at its stored width, even
    /// when both endpoints share storage or an earlier call warmed the cache.
    pub fn pow_rational(
        &self,
        numerator: &BigInt,
        denominator: &BigInt,
        precision: i32,
        budget: &mut DyadicBudget,
    ) -> Result<Image, IntervalError> {
        if let Some(result) = trivial(self.signs(), numerator, denominator, precision, budget)? {
            return Ok(result);
        }
        let (a, b) = self.bounds().expect("nonempty source");
        crate::rational_admission::reserve_reductions(a, b, budget)?;
        let (an, ad) = copy_endpoint(a, budget)?;
        // A point can share its exact source. Charge both endpoint copies on
        // the same schedule and reuse the already materialized coefficients.
        let upper;
        let (bn, bd) = if a.storage_identity() == b.storage_identity() {
            budget.reserve(an.bits().max(ad.bits()), 2, false)?;
            (&an, &ad)
        } else {
            upper = copy_endpoint(b, budget)?;
            (&upper.0, &upper.1)
        };
        image(
            End::Finite(&an, &ad, 0),
            End::Finite(bn, bd, 0),
            self.signs(),
            &Power::new(numerator, denominator, budget)?,
            precision,
            budget,
        )
    }
}
/// Charge the canonical magnitudes before copying them into the power kernel.
#[cfg(feature = "rational")]
fn copy_endpoint(
    x: &hyperreal::Rational,
    budget: &mut DyadicBudget,
) -> Result<(BigInt, BigInt), IntervalError> {
    let n = x.numerator();
    let d = x.denominator();
    budget.reserve(n.bits().max(d.bits()), 2, false)?;
    Ok((BigInt::from(n.clone()), BigInt::from(d.clone())))
}
/// Apply denominator validation, empty-source precedence and outward rounding of the constant one.
/// A nonempty source with nonzero exponent continues to branch selection.
fn trivial(
    signs: SignSet,
    n: &BigInt,
    d: &BigInt,
    precision: i32,
    budget: &mut DyadicBudget,
) -> Result<Option<Image>, IntervalError> {
    if d.is_zero() {
        return Err(IntervalError::ContainsZero);
    }
    if signs == SignSet::Empty {
        return Ok(Some(RangeEnclosure {
            range: IntervalSet2::empty(),
            domain: DomainCoverage::Complete,
        }));
    }
    if n.is_zero() {
        budget.reserve(1, 1, false)?;
        return Ok(Some(RangeEnclosure {
            range: IntervalSet2::from_interval(Extended::from_finite(if precision > 0 {
                DyadicInterval::new(BigInt::zero(), BigInt::one(), precision)?
            } else {
                DyadicInterval::point(BigInt::one(), 0)?
            })),
            domain: DomainCoverage::Complete,
        }));
    }
    Ok(None)
}
/// Select the defined sign branches of a connected source, enclose their images and merge
/// touching components. Coverage records any source members lost at zero or on the negative axis.
fn image(
    a: End<'_>,
    b: End<'_>,
    signs: SignSet,
    power: &Power,
    precision: i32,
    budget: &mut DyadicBudget,
) -> Result<Image, IntervalError> {
    let admit_negative = power.denominator.is_odd() && signs.contains_negative();
    let admit_positive = signs.contains_positive();
    let admit_zero = !power.negative && signs.contains_zero();
    if !admit_negative && !admit_positive && !admit_zero {
        return Err(IntervalError::EmptyDomain);
    }
    let domain = if (signs.contains_negative() && !admit_negative)
        || (signs.contains_zero() && !admit_zero)
    {
        DomainCoverage::Partial
    } else {
        DomainCoverage::Complete
    };
    budget.reserve(1, 1, false)?;
    let zero = BigInt::zero();
    let one = BigInt::one();
    let z = End::Finite(&zero, &one, 0);
    let negative = if admit_negative {
        let range = magnitude(
            if signs.contains_zero() { z } else { b },
            a,
            power,
            precision,
            budget,
        )?;
        if power.numerator.is_odd() {
            range.neg(budget)?
        } else {
            range
        }
    } else {
        Extended::empty()
    };
    let positive = if admit_positive {
        magnitude(
            if signs.contains_zero() { z } else { a },
            b,
            power,
            precision,
            budget,
        )?
    } else if admit_zero {
        Extended::from_finite(DyadicInterval::point(zero, 0)?)
    } else {
        Extended::empty()
    };
    Ok(RangeEnclosure {
        range: IntervalSet2::new(negative, positive, budget)?,
        domain,
    })
}
/// Enclose a branch given its endpoints in increasing order of magnitude. Inversion
/// swaps the extrema. An infinite upper limit produces a closed ray.
fn magnitude(
    a: End<'_>,
    b: End<'_>,
    power: &Power,
    precision: i32,
    budget: &mut DyadicBudget,
) -> Result<Extended, IntervalError> {
    let (a, b) = if power.negative { (b, a) } else { (a, b) };
    let lower = endpoint(a, power, precision, budget)?.expect("lower magnitude bound is finite");
    let upper = endpoint(b, power, precision, budget)?;
    let (lo, _, e) = lower.bounds().expect("nonempty point image");
    match upper {
        None => {
            budget.reserve(lo.bits().max(1), 1, false)?;
            Extended::above(DyadicInterval::point(lo.clone(), e)?)
        }
        Some(upper) => {
            let (_, hi, f) = upper.bounds().expect("nonempty point image");
            crate::extended_dyadic::closed_bounds(lo, e, hi, f, budget)
        }
    }
}
/// Evaluate a magnitude or its one-sided limit at zero or infinity. `None` denotes positive infinity.
fn endpoint(
    x: End<'_>,
    power: &Power,
    precision: i32,
    budget: &mut DyadicBudget,
) -> Result<Option<DyadicInterval>, IntervalError> {
    match x {
        End::Infinity if !power.negative => Ok(None),
        End::Infinity => Ok(Some(DyadicInterval::point(BigInt::zero(), 0)?)),
        End::Finite(n, _, _) if n.is_zero() && power.negative => Ok(None),
        End::Finite(n, _, _) if n.is_zero() => Ok(Some(DyadicInterval::point(BigInt::zero(), 0)?)),
        End::Finite(n, d, e) => point(n, d, e, power, precision, budget).map(Some),
    }
}
/// Enclose the power of a finite nonzero endpoint. Strip binary factors and try perfect
/// roots of the odd numerator and denominator. Otherwise scale the powered fraction
/// before integer root isolation, rounding up unless both division and extraction are exact.
fn point(
    n: &BigInt,
    d: &BigInt,
    e: i32,
    power: &Power,
    precision: i32,
    budget: &mut DyadicBudget,
) -> Result<DyadicInterval, IntervalError> {
    let nt = n.trailing_zeros().expect("nonzero numerator");
    let dt = d.trailing_zeros().expect("positive denominator");
    budget.reserve(n.bits().max(d.bits()).max(65), 4, false)?;
    let n = n.abs() >> usize::try_from(nt).map_err(|_| IntervalError::Overflow)?;
    let d = d >> usize::try_from(dt).map_err(|_| IntervalError::Overflow)?;
    let scale = BigInt::from(e) + BigInt::from(nt) - BigInt::from(dt);
    let (nr, ne) = root(&n, &power.denominator, budget)?;
    let (dr, de) = root(&d, &power.denominator, budget)?;
    budget.reserve(
        scale.bits().max(power.denominator.bits()).saturating_add(1),
        4,
        true,
    )?;
    let degree = BigInt::from(power.denominator.clone());
    let (root_scale, remainder) = scale.div_rem(&degree);
    let exact_root = ne && de && remainder.is_zero();
    let (n, d, scale) = if exact_root {
        (nr, dr, root_scale)
    } else {
        (n, d, scale)
    };
    let n = integer_power(&n, &power.numerator, budget)?;
    let d = integer_power(&d, &power.numerator, budget)?;
    budget.reserve(
        scale
            .bits()
            .saturating_add(power.numerator.bits())
            .saturating_add(1),
        3,
        true,
    )?;
    let scale = scale * BigInt::from(power.numerator.clone());
    let (n, d, scale) = if power.negative {
        (d, n, -scale)
    } else {
        (n, d, scale)
    };
    let precision = if exact_root
        && d.is_one()
        && let Some(e) = scale.to_i64()
        && i64::from(precision) <= e
    {
        if let Ok(stored) = i32::try_from(e) {
            return DyadicInterval::point(n, stored);
        }
        // Every requested grid contains this dyadic point. Use the coarsest
        // storable exponent so the checked quotient shifts only the excess.
        i32::MAX
    } else {
        precision
    };
    budget.reserve(
        scale
            .bits()
            .max(power.denominator.bits().saturating_add(32))
            .saturating_add(2),
        4,
        true,
    )?;
    let shift = if exact_root {
        scale - precision
    } else {
        scale - degree * precision
    };
    // If strictly smaller than one grid unit, no exponent-sized denominator is needed.
    if &shift + BigInt::from(n.bits()) < BigInt::from(d.bits()) {
        budget.reserve(1, 2, false)?;
        return DyadicInterval::new(BigInt::zero(), BigInt::one(), precision);
    }
    // Check the declared size reservation even when the shared quotient's
    // signed scale cannot represent this request. Overflow remains distinct.
    let shift = match shift.to_i64() {
        Some(shift) => shift,
        None => {
            if shift.abs() + BigInt::from(n.bits().max(d.bits())) > BigInt::from(budget.max_bits())
            {
                return Err(IntervalError::SizeExhausted);
            }
            return Err(IntervalError::Overflow);
        }
    };
    let (floor, ceil) = crate::dyadic::scaled_quotient(&n, &d, shift, budget)?;
    if exact_root {
        return DyadicInterval::new(floor, ceil, precision);
    }
    let (lower, exact) = root(&floor, &power.denominator, budget)?;
    budget.reserve(lower.bits().saturating_add(1), 2, false)?;
    let upper = if exact && floor == ceil {
        lower.clone()
    } else {
        &lower + 1
    };
    DyadicInterval::new(lower, upper, precision)
}
/// Raise a nonnegative integer to a positive integer exponent. Reserve the output width
/// and binary powering stages before invoking the arbitrary-precision backend.
fn integer_power(
    x: &BigInt,
    p: &BigUint,
    budget: &mut DyadicBudget,
) -> Result<BigInt, IntervalError> {
    if x.bits() <= 1 || p.is_one() {
        budget.reserve(x.bits().max(1), 1, false)?;
        return Ok(x.clone());
    }
    let bits = x
        .bits()
        .checked_mul(p.to_u64().ok_or(IntervalError::SizeExhausted)?)
        .ok_or(IntervalError::SizeExhausted)?;
    budget.reserve(bits, p.bits().saturating_mul(2), true)?;
    Ok(Pow::pow(x, p))
}
/// Return the integer floor of the positive-degree root of a nonnegative integer and
/// whether its power equals the radicand. A bit-length check recognizes floor one,
/// otherwise budgeted bisection maintains `lo^q <= x < hi^q`.
fn root(
    x: &BigInt,
    q: &BigUint,
    budget: &mut DyadicBudget,
) -> Result<(BigInt, bool), IntervalError> {
    budget.reserve(x.bits().max(q.bits()).max(1), 2, false)?;
    if x.bits() <= 1 || q.is_one() {
        return Ok((x.clone(), true));
    }
    let degree = q.to_u64().unwrap_or(u64::MAX);
    if degree >= x.bits() {
        return Ok((BigInt::one(), false));
    }
    let bits = x.bits();
    let shift = (bits - 1) / degree;
    budget.reserve(shift.saturating_add(2), 4, false)?;
    let mut lo = BigInt::one() << usize::try_from(shift).map_err(|_| IntervalError::Overflow)?;
    let mut hi = &lo << 1usize;
    loop {
        budget.reserve(hi.bits().saturating_add(1), 4, false)?;
        if &hi - &lo == BigInt::one() {
            break;
        }
        let mid = (&lo + &hi) >> 1usize;
        if integer_power(&mid, q, budget)? <= *x {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let exact = integer_power(&lo, q, budget)? == *x;
    Ok((lo, exact))
}
