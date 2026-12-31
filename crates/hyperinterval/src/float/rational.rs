//! Direct projection of exact rational intervals onto the two finite IEEE grids.

use super::{BINARY32, BINARY64, F32Enclosure, F64Enclosure, IntervalError, qualify};

/// Instantiate directed rational endpoint conversion at the selected IEEE width.
macro_rules! projection {
    ($name:ident, $format:ident) => {
        impl $name {
            /// Tightest finite IEEE enclosure of a closed exact rational interval.
            ///
            /// Each endpoint rounds outward on its own binary grid. A fraction
            /// such as 1/10 lies between adjacent IEEE values. An endpoint closer
            /// to zero than the least subnormal rounds outward to zero or that subnormal.
            /// Returns [`IntervalError::Overflow`] if a finite endpoint cannot
            /// enclose the source. Empty succeeds without work on every target.
            ///
            /// Requires the `rational` and `dyadic` features. Nonempty inputs
            /// first require a qualified environment. Both endpoints share the
            /// caller's budget. Each spends one unit on magnitude inspection.
            /// Zero and clear underflow or overflow need only that unit. Otherwise
            /// let `F` be the stored fraction width (23 or 52) and `k` the numerator
            /// bit length minus the denominator bit length. Scale the stored ratio
            /// by `2^(-g)`, where `g = max(minimum, k - 1 - F)` and `minimum` is the
            /// least subnormal exponent. For `w` one greater than the larger scaled
            /// bit length, division reserves `4*w*w` work at width `w`. Projection
            /// then reserves a linear stage of width `F + 3`.
            ///
            /// A width above the limit gives [`IntervalError::SizeExhausted`].
            /// Insufficient work gives [`IntervalError::WorkExhausted`]. Earlier
            /// reservations remain spent on error. The source is unchanged and
            /// no partial interval is returned.
            #[inline]
            pub fn from_rational(
                source: &crate::RationalInterval,
                budget: &mut crate::DyadicBudget,
            ) -> Result<Self, IntervalError> {
                let Some((lo, hi)) = source.bounds() else {
                    return Ok(Self::empty());
                };
                qualify()?;
                Self::from_bits(
                    $format.rational_bound(lo, false, budget)?,
                    $format.rational_bound(hi, true, budget)?,
                )
            }
        }
    };
}

projection!(F32Enclosure, BINARY32);
projection!(F64Enclosure, BINARY64);
