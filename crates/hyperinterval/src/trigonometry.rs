//! Certified quadrant selection, interior extrema and budgeted Taylor tails.
use crate::dyadic::scaled_quotient;
use crate::{
    DomainCoverage, DyadicBudget, DyadicInterval, ExtendedInterval, ExtendedIntervalView as View,
    IntervalError, RangeEnclosure,
};
use num_bigint::BigInt;
use num_integer::Integer;
use num_traits::{One, Signed, ToPrimitive, Zero};
/// Dyadic enclosure of the selected trigonometric image and its local coverage.
type Image = RangeEnclosure<DyadicInterval>;
/// Selects the endpoint series, quadrant sign and interior extrema.
#[derive(Clone, Copy)]
pub(crate) enum Function {
    /// Sine of the source angle in radians.
    Sin,
    /// Cosine of the source angle in radians.
    Cos,
}
/// Borrowed exact angle n·2^e/d in radians. A range supplies ordered ends with a shared scale.
#[derive(Clone, Copy)]
pub(crate) struct Source<'a> {
    /// Signed numerator before applying the binary scale.
    pub(crate) n: &'a BigInt,
    /// Strictly positive denominator.
    pub(crate) d: &'a BigInt,
    /// Exponent of the exact power of two applied to the fraction.
    pub(crate) e: i32,
}
/// Phase information for one endpoint. Extrema use the signed index, while
/// the endpoint series uses the quadrant and residual of the magnitude.
pub(crate) struct Reduced {
    /// Floor of the signed source angle divided by π/2.
    pub(crate) index: BigInt,
    /// Floor of the absolute angle divided by π/2, reduced modulo four.
    pub(crate) quadrant: u8,
    /// Whether odd symmetry must reflect the value for a negative source.
    pub(crate) negative: bool,
    /// Whether the source is exactly zero, with known sine and cosine.
    pub(crate) zero: bool,
    /// Outward enclosure of the nonnegative residual after subtracting whole quarter turns.
    pub(crate) argument: DyadicInterval,
}

/// Charge for copying both endpoint fractions and for any deferred reductions
/// before reading their canonical coefficients. The allowance includes a GCD
/// and two divisions per possible reduction, regardless of cache warmth.
#[cfg(feature = "rational")]
pub(crate) fn reserve_rational_sources(
    left: &hyperreal::Rational,
    right: &hyperreal::Rational,
    budget: &mut DyadicBudget,
) -> Result<(), IntervalError> {
    let (_, left_num, left_den) = left.ratio_parts();
    let (_, right_num, right_den) = right.ratio_parts();
    budget.reserve(
        left_num
            .bits()
            .max(left_den.bits())
            .max(right_num.bits())
            .max(right_den.bits()),
        4,
        false,
    )?;
    crate::rational_admission::reserve_reductions(left, right, budget)
}

/// Copy a canonical signed numerator and positive denominator after
/// [`reserve_rational_sources`] has admitted both endpoints.
#[cfg(feature = "rational")]
#[inline]
pub(crate) fn signed_rational_source(value: &hyperreal::Rational) -> (BigInt, BigInt) {
    let (sign, numerator, denominator) = if value.reduction_input_bits() == 0 {
        value.ratio_parts()
    } else {
        (value.sign(), value.numerator(), value.denominator())
    };
    (
        BigInt::from_biguint(sign, numerator.clone()),
        BigInt::from(denominator.clone()),
    )
}

impl DyadicInterval {
    /// Tight outward sine image on the requested dyadic grid. Certified phase
    /// reduction and interior extrema are included; this is not endpoint-only.
    /// All work shares the caller's size/work budget. Empty maps to empty and
    /// local coverage is Complete. Exhaustion never publishes a partial image.
    pub fn sin(&self, precision: i32, budget: &mut DyadicBudget) -> Result<Image, IntervalError> {
        self.trig(Function::Sin, precision, budget)
    }
    /// Tight outward cosine image, including every interior extremum. See
    /// [`Self::sin`] and [`DyadicBudget`] for coverage and resource semantics.
    pub fn cos(&self, precision: i32, budget: &mut DyadicBudget) -> Result<Image, IntervalError> {
        self.trig(Function::Cos, precision, budget)
    }
    /// Pass the stored dyadic mantissas and their common scale to phase reduction.
    fn trig(
        &self,
        function: Function,
        precision: i32,
        budget: &mut DyadicBudget,
    ) -> Result<Image, IntervalError> {
        let Some((a, b, e)) = self.bounds() else {
            return complete(Self::empty());
        };
        budget.reserve(1, 1, false)?;
        let one = BigInt::one();
        range(
            Source { n: a, d: &one, e },
            Source { n: b, d: &one, e },
            function,
            precision,
            budget,
        )
    }
}
#[cfg(feature = "rational")]
impl crate::RationalInterval {
    /// Tight outward sine image of the exact rational source. Requires
    /// rational+dyadic. Phase selection, extrema and all refinements share the
    /// caller's budget. Ingress reserves four linear copies at the larger
    /// stored endpoint width, then three quadratic stages at each endpoint's
    /// possible reduction width before accessing either reduced fraction.
    /// These charges are independent of cache warmth.
    pub fn sin(&self, precision: i32, budget: &mut DyadicBudget) -> Result<Image, IntervalError> {
        self.trig(Function::Sin, precision, budget)
    }
    /// Tight outward cosine image of the exact rational source, including
    /// interior extrema and Complete local domain coverage.
    pub fn cos(&self, precision: i32, budget: &mut DyadicBudget) -> Result<Image, IntervalError> {
        self.trig(Function::Cos, precision, budget)
    }
    /// Admit both exact fractions before copying either endpoint for phase reduction.
    fn trig(
        &self,
        function: Function,
        precision: i32,
        budget: &mut DyadicBudget,
    ) -> Result<Image, IntervalError> {
        let Some((a, b)) = self.bounds() else {
            return complete(DyadicInterval::empty());
        };
        reserve_rational_sources(a, b, budget)?;
        let (an, ad) = signed_rational_source(a);
        let (bn, bd) = signed_rational_source(b);
        range(
            Source {
                n: &an,
                d: &ad,
                e: 0,
            },
            Source {
                n: &bn,
                d: &bd,
                e: 0,
            },
            function,
            precision,
            budget,
        )
    }
}
impl ExtendedInterval<DyadicInterval> {
    /// Tight outward sine image. Every nonempty unbounded connected source
    /// reaches both extrema; finite sources use certified phase selection.
    pub fn sin(&self, precision: i32, budget: &mut DyadicBudget) -> Result<Image, IntervalError> {
        match self.view() {
            View::Empty => complete(DyadicInterval::empty()),
            View::Finite(x) => x.sin(precision, budget),
            _ => complete(whole(precision, budget)?),
        }
    }
    /// Tight outward cosine image, including unbounded-source extrema.
    /// Coverage is locally Complete; retain earlier operations' receipts.
    pub fn cos(&self, precision: i32, budget: &mut DyadicBudget) -> Result<Image, IntervalError> {
        match self.view() {
            View::Empty => complete(DyadicInterval::empty()),
            View::Finite(x) => x.cos(precision, budget),
            _ => complete(whole(precision, budget)?),
        }
    }
}
/// Attach complete real-domain coverage for the current operation.
fn complete(range: DyadicInterval) -> Result<Image, IntervalError> {
    Ok(RangeEnclosure {
        range,
        domain: DomainCoverage::Complete,
    })
}
/// Round both attained extrema of the full image [−1, 1] outward on the requested grid.
fn whole(precision: i32, budget: &mut DyadicBudget) -> Result<DyadicInterval, IntervalError> {
    budget.reserve(1, 2, false)?;
    DyadicInterval::new((-1).into(), 1.into(), precision.max(0))
}
/// Prove that the source is at least eight radians wide, hence contains a full period.
/// Dyadic ends have a common exponent and denominator one. Rational ends with
/// differing denominators enter with exponent zero.
pub(crate) fn wide(
    a: Source<'_>,
    b: Source<'_>,
    budget: &mut DyadicBudget,
) -> Result<bool, IntervalError> {
    if a.d == b.d {
        budget.reserve(a.n.bits().max(b.n.bits()).saturating_add(1), 1, false)?;
        return Ok(!crate::dyadic_order::compare(&(b.n - a.n), a.e, a.d, 3, budget)?.is_lt());
    }
    let bits =
        b.n.bits()
            .saturating_add(a.d.bits())
            .max(a.n.bits().saturating_add(b.d.bits()))
            .max(a.d.bits().saturating_add(b.d.bits()))
            .saturating_add(1);
    budget.reserve(bits, 4, true)?;
    let width = b.n * a.d - a.n * b.d;
    let denominator = a.d * b.d;
    Ok(!crate::dyadic_order::compare(&width, 0, &denominator, 3, budget)?.is_lt())
}
/// Enclose the endpoints and all crossed extrema on the requested grid. Refine
/// the working grid until both the phases and the endpoint bounds are certified.
fn range(
    a: Source<'_>,
    b: Source<'_>,
    function: Function,
    precision: i32,
    budget: &mut DyadicBudget,
) -> Result<Image, IntervalError> {
    if wide(a, b, budget)? {
        return complete(whole(precision, budget)?);
    }
    if a.n.is_zero() && b.n.is_zero() {
        budget.reserve(1, 2, false)?;
        return complete(match function {
            Function::Sin => DyadicInterval::point(0.into(), 0)?,
            Function::Cos if precision <= 0 => DyadicInterval::point(1.into(), 0)?,
            Function::Cos => DyadicInterval::new(0.into(), 1.into(), precision)?,
        });
    }
    let size = |x: Source<'_>| {
        (i128::from(x.n.bits()) - i128::from(x.d.bits()) + i128::from(x.e) + 1).max(0)
    };
    let magnitude = size(a).max(size(b));
    let initial = i128::from(precision.min(-4)) - 16 - magnitude;
    // Both the quotient and the cancellation residual need magnitude bits.
    let reservation =
        u64::try_from(magnitude - initial + 4).map_err(|_| IntervalError::SizeExhausted)?;
    budget.reserve(reservation, 1, false)?;
    let mut working = i32::try_from(initial).map_err(|_| IntervalError::Overflow)?;
    loop {
        budget.reserve(2, 1, false)?;
        let half_pi = crate::arctangent::quarter_pi(working, budget)?
            .mul(&DyadicInterval::point(2.into(), 0)?, budget)?;
        if let Some(left) = reduce(a, &half_pi, working, budget)? {
            if a.n == b.n && a.d == b.d {
                if let Some(value) = evaluate(left, function, precision, working, budget)? {
                    return complete(value);
                }
            } else if let Some(right) = reduce(b, &half_pi, working, budget)? {
                let (minimum, maximum) = extrema(&left.index, &right.index, function, budget)?;
                if minimum && maximum {
                    return complete(whole(precision, budget)?);
                }
                if let (Some(left), Some(right)) = (
                    evaluate(left, function, precision, working, budget)?,
                    evaluate(right, function, precision, working, budget)?,
                ) {
                    let mut image = left.hull(&right, budget)?;
                    // Select only the reached extremum's outward bound on the output grid.
                    // On a coarse grid, aligning the endpoint images to exact ±1 first
                    // would require space proportional to the grid exponent.
                    let extremum_scale = precision.max(0);
                    if minimum {
                        budget.reserve(1, 1, false)?;
                        image = image
                            .hull(&DyadicInterval::point((-1).into(), extremum_scale)?, budget)?;
                    }
                    if maximum {
                        budget.reserve(1, 1, false)?;
                        image = image
                            .hull(&DyadicInterval::point(1.into(), extremum_scale)?, budget)?;
                    }
                    return complete(image);
                }
            }
        }
        working = working.checked_mul(2).ok_or(IntervalError::Overflow)?;
    }
}
/// Divide the magnitude by an enclosure of π/2. Adjacent integer bounds determine
/// its floor because a nonzero rational cannot be an exact multiple of π/2.
/// Return None to request finer precision if the quotient still spans several cells.
pub(crate) fn reduce(
    source: Source<'_>,
    half_pi: &DyadicInterval,
    working: i32,
    budget: &mut DyadicBudget,
) -> Result<Option<Reduced>, IntervalError> {
    budget.reserve(source.n.bits().max(source.d.bits()).max(1), 3, false)?;
    if source.n.is_zero() {
        return Ok(Some(Reduced {
            index: 0.into(),
            quadrant: 0,
            negative: false,
            zero: true,
            argument: DyadicInterval::point(0.into(), 0)?,
        }));
    }
    let negative = source.n.is_negative();
    let magnitude = source.n.abs();
    let shift = i64::from(source.e) - i64::from(working);
    let (a, b) = if i128::from(magnitude.bits()) + i128::from(shift) < i128::from(source.d.bits()) {
        budget.reserve(1, 2, false)?;
        (0.into(), 1.into())
    } else {
        scaled_quotient(&magnitude, source.d, shift, budget)?
    };
    let argument = DyadicInterval::new(a, b, working)?;
    let quotient = argument.div(half_pi, 0, budget)?;
    let (a, b, e) = quotient
        .bounds()
        .expect("positive divisor and nonempty argument");
    budget.reserve(a.bits().max(b.bits()).saturating_add(1), 3, false)?;
    if e != 0 || !(b - a).is_one() {
        return Ok(None);
    }
    // A nonzero rational divided by pi/2 is not an integer. Even if an
    // enclosure end is an integer, adjacent integer bounds select its floor.
    let k = a.clone();
    budget.reserve(k.bits().max(3), 2, false)?;
    let quadrant = k.mod_floor(&4.into()).to_u8().expect("residue in 0..4");
    let residual = if k.is_zero() {
        argument
    } else {
        argument.sub(
            &half_pi.mul(&DyadicInterval::point(k.clone(), 0)?, budget)?,
            budget,
        )?
    };
    budget.reserve(2, 2, false)?;
    let residual = residual.intersection(&DyadicInterval::new(0.into(), 2.into(), 0)?, budget)?;
    let index = if negative { -k - 1 } else { k };
    Ok(Some(Reduced {
        index,
        quadrant,
        negative,
        zero: false,
        argument: residual,
    }))
}
/// Report whether −1 and +1, respectively, occur at a quarter-turn boundary
/// after the left phase index through the right one. Four crossings include both.
pub(crate) fn extrema(
    a: &BigInt,
    b: &BigInt,
    function: Function,
    budget: &mut DyadicBudget,
) -> Result<(bool, bool), IntervalError> {
    budget.reserve(a.bits().max(b.bits()).saturating_add(3), 6, false)?;
    if b - a >= BigInt::from(4) {
        return Ok((true, true));
    }
    let mut minimum = false;
    let mut maximum = false;
    for offset in 1..=3 {
        let index: BigInt = a + offset;
        if &index > b {
            break;
        }
        let residue = index.mod_floor(&4.into()).to_u8().expect("residue in 0..4");
        minimum |= residue
            == match function {
                Function::Sin => 3,
                Function::Cos => 2,
            };
        maximum |= residue
            == match function {
                Function::Sin => 1,
                Function::Cos => 0,
            };
    }
    Ok((minimum, maximum))
}
/// Evaluate a reduced endpoint with its quadrant sign and odd/even symmetry.
/// A nonadjacent outward grid pair requests refinement.
fn evaluate(
    source: Reduced,
    function: Function,
    precision: i32,
    working: i32,
    budget: &mut DyadicBudget,
) -> Result<Option<DyadicInterval>, IntervalError> {
    budget.reserve(1, 2, false)?;
    let one = DyadicInterval::point(1.into(), 0)?;
    let value = if source.zero {
        match function {
            Function::Sin => DyadicInterval::point(0.into(), 0)?,
            Function::Cos => one,
        }
    } else {
        let cosine = match function {
            Function::Sin => source.quadrant % 2 == 1,
            Function::Cos => matches!(source.quadrant, 0 | 2),
        };
        let negative = match function {
            Function::Sin => (source.quadrant >= 2) ^ source.negative,
            Function::Cos => source.quadrant == 1 || source.quadrant == 2,
        };
        let value = series(source.argument, cosine, working, budget)?
            .intersection(&DyadicInterval::new(0.into(), 1.into(), 0)?, budget)?;
        if negative { value.neg(budget)? } else { value }
    };
    let rounded = if source.zero && precision <= 0 {
        value
    } else {
        value.regrid(precision, budget)?
    };
    let (a, b, e) = rounded
        .bounds()
        .expect("selected quadrant retains a real function value");
    budget.reserve(a.bits().max(b.bits()).saturating_add(1), 1, false)?;
    let gap = b - a;
    Ok(if gap.is_zero() || (gap.is_one() && e == precision) {
        Some(rounded)
    } else {
        None
    })
}
/// Enclose the sine or cosine series on a nonnegative residual bounded by two.
/// Beyond the initial cosine term the factorial terms decrease. Directed
/// arithmetic encloses their sum and the signed first omitted term bounds the tail.
pub(crate) fn series(
    argument: DyadicInterval,
    cosine: bool,
    working: i32,
    budget: &mut DyadicBudget,
) -> Result<DyadicInterval, IntervalError> {
    budget.reserve(1, 4, false)?;
    let zero = DyadicInterval::point(0.into(), 0)?;
    let tolerance = DyadicInterval::new(0.into(), 1.into(), working)?;
    let square = argument.square(budget)?.regrid(working, budget)?;
    let mut term = if cosine {
        DyadicInterval::point(1.into(), 0)?
    } else {
        argument
    };
    let mut sum = zero.clone();
    let mut subtract = false;
    let mut n = if cosine { 0u64 } else { 1u64 };
    loop {
        let stop = term.subset_of(&tolerance, budget)?;
        if stop {
            let tail = if subtract { term.neg(budget)? } else { term };
            return sum.add(&tail.hull(&zero, budget)?, budget);
        }
        sum = if subtract {
            sum.sub(&term, budget)?
        } else {
            sum.add(&term, budget)?
        };
        // Work exhaustion precedes counter overflow; multiply as BigInts so
        // the two-index product has no machine-word overflow boundary.
        budget.reserve(
            u64::from(u64::BITS - (n + 2).leading_zeros()).saturating_mul(2),
            3,
            true,
        )?;
        let denominator = BigInt::from(n + 1) * BigInt::from(n + 2);
        term = term.mul(&square, budget)?.div(
            &DyadicInterval::point(denominator, 0)?,
            working,
            budget,
        )?;
        subtract = !subtract;
        n += 2;
    }
}
