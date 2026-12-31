//! Binary fixed-point intervals, unsigned widths and exact conversions to host carriers.

use crate::IntervalError;
use crate::bounds::{Bounds, set_relations};

/// Limits fixed-point storage to the signed widths with qualified widened arithmetic.
mod sealed {
    /// Implemented for i32 and i64, whose endpoint products fit in i128.
    pub trait Sealed {}
    impl Sealed for i32 {}
    impl Sealed for i64 {}
}

/// Signed fixed-point endpoint family, sealed to i32 and i64.
pub trait FixedEndpoint: sealed::Sealed + Copy + Ord {
    /// Number of bits including the sign bit.
    const BITS: u32;
    /// Exact zero lattice numerator.
    const ZERO: Self;
}

impl FixedEndpoint for i32 {
    /// The i32 format admits 0 through 31 fractional bits.
    const BITS: u32 = 32;
    /// Numerator of the origin on every valid binary grid.
    const ZERO: Self = 0;
}
impl FixedEndpoint for i64 {
    /// The i64 format admits 0 through 63 fractional bits.
    const BITS: u32 = 64;
    /// Numerator of the origin on every valid binary grid.
    const ZERO: Self = 0;
}

/// Closed real interval `[lower / 2^FRAC, upper / 2^FRAC]`, or empty.
///
/// The endpoints are exact lattice numerators, not floating-point estimates.
/// All constructors, including `empty`, require `FRAC < I::BITS`. The i32
/// family includes Q2.30; i64 includes Q31.32. Storage and set relations are
/// allocation-free `no_std`. Empty is a separate state, never reversed bounds.
/// Serde stores an optional numerator pair. In JSON, empty is `null`. The
/// receiving type supplies the binary scale and validates it even for empty.
/// Reading the same numerators at another valid scale reinterprets their values.
/// To preserve the represented interval on a finer grid, deserialize at the
/// original scale and then call `rescale`, which also checks endpoint overflow.
/// Hyperlimit, not this carrier, owns any final scalar predicate decision.
///
/// A fixed-point affine map takes both its coefficient and its translation
/// in grid units. It narrows only after adding the translation. On a Q2.30
/// grid the product 1.5 × 1.5 exceeds the positive limit, but subtracting
/// one in the same operation gives the representable singleton 1.25.
///
/// ```
/// use hyperinterval::{FixedInterval, IntervalError};
/// let unit = 1_i32 << 30;
/// let one_and_half = unit + unit / 2;
/// let x = FixedInterval::<i32, 30>::point(one_and_half)?;
/// assert_eq!(x.checked_mul(&x), Err(IntervalError::Overflow));
/// let image = x.affine(one_and_half, -unit)?;
/// assert_eq!(image.rescale::<2>()?.bounds(), Some((5, 5)));
/// # Ok::<(), IntervalError>(())
/// ```
///
/// Only qualified endpoint widths can instantiate the carrier:
///
/// ```compile_fail
/// use hyperinterval::FixedInterval;
/// let _ = FixedInterval::<u64, 32>::point(0);
/// ```
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct FixedInterval<I: FixedEndpoint, const FRAC: u32> {
    /// Ordered lattice numerators, or no pair for the empty set.
    bounds: Option<Bounds<I>>,
}

impl<I: FixedEndpoint, const FRAC: u32> FixedInterval<I, FRAC> {
    /// Store numerators whose order the caller has proved. Validate the scale as at public ingress.
    pub(crate) fn from_ordered(lower: I, upper: I) -> Result<Self, IntervalError> {
        Self::validate_scale()?;
        Ok(Self {
            bounds: Some(Bounds::ordered(lower, upper)),
        })
    }

    /// Require the fractional-bit count to leave room for the sign bit.
    fn validate_scale() -> Result<(), IntervalError> {
        if FRAC < I::BITS {
            Ok(())
        } else {
            Err(IntervalError::InvalidScale)
        }
    }

    /// Constructs a nonempty interval from exact lattice numerators.
    ///
    /// Rejects unsupported scales before checking endpoint order.
    pub fn new(lower: I, upper: I) -> Result<Self, IntervalError> {
        Self::validate_scale()?;
        Ok(Self {
            bounds: Some(Bounds::new(lower, upper)?),
        })
    }

    /// Constructs an empty set after validating the type's fixed-point scale.
    pub fn empty() -> Result<Self, IntervalError> {
        Self::validate_scale()?;
        Ok(Self { bounds: None })
    }

    /// Constructs a singleton from an exact lattice numerator.
    pub fn point(value: I) -> Result<Self, IntervalError> {
        Self::validate_scale()?;
        Ok(Self {
            bounds: Some(Bounds::point(value)),
        })
    }

    set_relations!();

    /// Converts endpoint storage exactly, retaining the fixed-point scale.
    ///
    /// The destination scale is validated even for empty sets. An endpoint
    /// outside the destination range returns `Overflow`.
    pub fn convert<J: FixedEndpoint + TryFrom<I>>(
        &self,
    ) -> Result<FixedInterval<J, FRAC>, IntervalError> {
        let empty = FixedInterval::<J, FRAC>::empty()?;
        match self.bounds() {
            // Successful integer conversion is exact and preserves order.
            Some((lower, upper)) => FixedInterval::from_ordered(
                J::try_from(lower).map_err(|_| IntervalError::Overflow)?,
                J::try_from(upper).map_err(|_| IntervalError::Overflow)?,
            ),
            None => Ok(empty),
        }
    }
}

#[cfg(feature = "serde")]
impl<I: FixedEndpoint + serde::Serialize, const FRAC: u32> serde::Serialize
    for FixedInterval<I, FRAC>
{
    /// Write the optional numerator pair in lower-to-upper order.
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        self.bounds().serialize(serializer)
    }
}

#[cfg(feature = "serde")]
impl<'de, I: FixedEndpoint + serde::Deserialize<'de>, const FRAC: u32> serde::Deserialize<'de>
    for FixedInterval<I, FRAC>
{
    /// Validate the receiving scale and reconstruct an empty or ordered interval.
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        match Option::<(I, I)>::deserialize(deserializer)? {
            None => Self::empty(),
            Some((lower, upper)) => Self::new(lower, upper),
        }
        .map_err(serde::de::Error::custom)
    }
}

/// An exact nonnegative width `numerator / 2^FRAC`, including a full signed range.
///
/// Unlike a signed interval endpoint, this stores every u64 lattice distance.
/// Equality and ordering compare mathematical values within the fixed scale.
/// Serialization stores the numerator; the receiving type supplies the scale.
/// Reading a numerator at a different scale can succeed and change the distance.
/// Carry the source scale in the enclosing schema when exchanging widths.
///
/// ```
/// # #[cfg(feature = "serde")] {
/// use hyperinterval::FixedWidth;
/// let half = FixedWidth::<1>::new(1)?;
/// let wire = serde_json::to_string(&half)?;
/// assert_eq!(wire, "1");
/// let restored: FixedWidth<1> = serde_json::from_str(&wire)?;
/// assert_eq!(restored, half);
/// let whole: FixedWidth<0> = serde_json::from_str(&wire)?;
/// assert_eq!(whole.to_interval()?.rescale::<1>()?.bounds(), Some((2, 2)));
/// assert_eq!(half.to_interval()?.bounds(), Some((1, 1)));
/// # }
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd, Hash)]
pub struct FixedWidth<const FRAC: u32> {
    /// Distance between endpoints in units of the type’s binary grid.
    numerator: u64,
}
/// Construct a scale-checked unsigned distance and project it onto the signed grid.
impl<const FRAC: u32> FixedWidth<FRAC> {
    /// Constructs a width, requiring the shared fixed families' `FRAC < 64`.
    pub fn new(numerator: u64) -> Result<Self, IntervalError> {
        if FRAC >= 64 {
            return Err(IntervalError::InvalidScale);
        }
        Ok(Self { numerator })
    }
    /// Exact distance in units of `2^-FRAC`, with no signed narrowing.
    pub const fn numerator(&self) -> u64 {
        self.numerator
    }
    /// Number of binary fractional places in this value's type.
    pub const fn fraction_bits(&self) -> u32 {
        FRAC
    }
    /// Exact singleton projection into the signed i64 fixed family, or typed
    /// overflow. Failure leaves this exact unsigned width available for use.
    pub fn to_interval(&self) -> Result<FixedInterval<i64, FRAC>, IntervalError> {
        let numerator = i64::try_from(self.numerator).map_err(|_| IntervalError::Overflow)?;
        FixedInterval::<i64, FRAC>::point(numerator)
    }
}
#[cfg(feature = "serde")]
impl<const F: u32> serde::Serialize for FixedWidth<F> {
    /// Encode the unsigned distance in lattice units.
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        self.numerator.serialize(serializer)
    }
}
#[cfg(feature = "serde")]
impl<'de, const F: u32> serde::Deserialize<'de> for FixedWidth<F> {
    /// Validate the receiving scale before exposing the decoded distance.
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        Self::new(u64::deserialize(deserializer)?).map_err(serde::de::Error::custom)
    }
}

#[cfg(any(feature = "dyadic", feature = "rational"))]
impl<I: FixedEndpoint + Into<i64>, const FRAC: u32> FixedInterval<I, FRAC> {
    /// Converts both exact lattice endpoints directly to a normalized dyadic interval.
    ///
    /// Before materializing the mantissas, reserves two linear stages at their
    /// maximum magnitude bit length, charging at least one unit per stage.
    /// A size or work denial leaves the budget untouched. Empty requires no work.
    #[cfg(feature = "dyadic")]
    pub fn to_dyadic(
        &self,
        budget: &mut crate::DyadicBudget,
    ) -> Result<crate::DyadicInterval, IntervalError> {
        let Some((lower, upper)) = self.bounds() else {
            return Ok(crate::DyadicInterval::empty());
        };
        let (lower, upper) = (lower.into(), upper.into());
        let magnitude = lower.unsigned_abs().max(upper.unsigned_abs());
        budget.reserve(u64::from(u64::BITS - magnitude.leading_zeros()), 2, false)?;
        crate::DyadicInterval::new(lower.into(), upper.into(), -(FRAC as i32))
    }

    /// Converts the whole closed interval exactly, using the lattice denominator
    /// for both rational endpoints. Empty maps to empty.
    #[cfg(feature = "rational")]
    pub fn to_rational(&self) -> crate::RationalInterval {
        let Some((lower, upper)) = self.bounds() else {
            return crate::RationalInterval::empty();
        };
        // FixedInterval construction proves FRAC < I::BITS <= 64.
        let denominator = 1_u64 << FRAC;
        let endpoint = |n: I| {
            hyperreal::Rational::fraction(n.into(), denominator)
                .expect("fixed-point denominator is a positive power of two")
        };
        let a = endpoint(lower);
        if lower == upper {
            crate::RationalInterval::point(a)
        } else {
            crate::RationalInterval::ordered(a, endpoint(upper))
        }
    }
}
