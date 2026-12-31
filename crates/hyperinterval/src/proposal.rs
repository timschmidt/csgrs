//! Native binary32 and binary64 endpoint estimates for proposing work to an exact verifier.

use crate::IntervalError;
use crate::bounds::Bounds;
use crate::ieee::{BINARY32, BINARY64};
use core::cmp::Ordering;

/// Generate one proposal type using its native arithmetic and matching IEEE bit width.
macro_rules! proposal {
    ($name:ident, $float:ty, $bits:ty, $format:ident) => {
        /// Finite primitive endpoint estimates for non-authoritative proposals.
        ///
        /// Arithmetic uses the native float environment and is not directed
        /// outward. These estimates cannot prove containment, exclusion, sign,
        /// or topology. Certify a proposed operation by replaying its exact
        /// source through an authoritative backend. No proposal-to-certificate
        /// conversion exists.
        ///
        /// Empty operands propagate through arithmetic after division and affine input
        /// checks. A nonfinite arithmetic candidate yields [`IntervalError::Overflow`].
        /// Serde writes an optional pair of unsigned IEEE bit patterns. Replay at the
        /// original width restores the estimates, with either input zero sign encoded as +0.
        /// The application supplies the format width and the fact that these bits are
        /// estimates. A strict enclosure of the same width uses the same endpoint
        /// encoding. Reading the bits as exact endpoints cannot certify the proposed
        /// computation. Retain its source separately for verification.
        #[doc = concat!(
            "\n```compile_fail,E0599\nuse hyperinterval::", stringify!($name), " as Proposal;\n",
            "let p = Proposal::point(1.0).unwrap();\np.contains_point(1.0);\n```\n",
            "\n```compile_fail,E0599\nuse hyperinterval::", stringify!($name), " as Proposal;\n",
            "let p = Proposal::point(1.0).unwrap();\np.signs();\n```"
        )]
        #[cfg_attr(feature = "rational", doc = concat!(
            "\n```compile_fail,E0277\nuse hyperinterval::", stringify!($name), " as Proposal;\n",
            "let p = Proposal::point(1.0).unwrap();\nlet _: hyperinterval::RationalInterval = p.into();\n```"
        ))]
        #[derive(Clone, Copy, Debug)]
        pub struct $name {
            /// Finite ordered native estimates, absent for the empty proposal.
            estimates: Option<Bounds<$float>>,
        }

        // Equality compares canonical stored bits, not native floating-point
        // predicates that may be affected by subnormal environment settings.
        impl PartialEq for $name {
            /// Compare the canonical endpoint encodings, including subnormals, or two empty states.
            fn eq(&self, other: &Self) -> bool {
                let bits =
                    |value: &Self| value.estimates().map(|(a, b)| (a.to_bits(), b.to_bits()));
                bits(self) == bits(other)
            }
        }

        impl Eq for $name {}

        impl $name {
            /// Reject a NaN or infinity with [`IntervalError::NonFiniteEndpoint`]
            /// before checking order. Both zero signs become +0. Finite endpoints
            /// in descending numerical order give [`IntervalError::ReversedEndpoints`].
            /// The bit comparison distinguishes every subnormal from zero.
            #[inline]
            pub fn new(lower: $float, upper: $float) -> Result<Self, IntervalError> {
                Self::from_bits(lower.to_bits(), upper.to_bits())
            }

            /// Validate both encodings before using their native views. The out-of-line integer
            /// boundary preserves subnormal distinctions under denormals-are-zero mode.
            #[inline(never)]
            fn from_bits(lower: $bits, upper: $bits) -> Result<Self, IntervalError> {
                let (a, b) = $format.ordered_finite_pair(u64::from(lower), u64::from(upper))?;
                Ok(Self::from_ordered_bits(a as $bits, b as $bits))
            }

            /// Store two finite, zero-canonicalized encodings in previously established order.
            fn from_ordered_bits(lower: $bits, upper: $bits) -> Self {
                Self {
                    estimates: Some(Bounds::ordered(
                        <$float>::from_bits(lower),
                        <$float>::from_bits(upper),
                    )),
                }
            }

            /// A single finite proposed value, without an exact-source claim.
            pub fn point(value: $float) -> Result<Self, IntervalError> {
                Self::new(value, value)
            }

            /// An explicit empty proposal, distinct from an invalid estimate.
            pub const fn empty() -> Self {
                Self { estimates: None }
            }

            /// Whether no estimate is present; this is not a proof of an empty source.
            pub fn is_empty(&self) -> bool {
                self.estimates.is_none()
            }

            /// Endpoint estimates, or None for empty. No enclosure guarantee.
            pub fn estimates(&self) -> Option<($float, $float)> {
                self.estimates.map(Bounds::endpoints)
            }

            /// Native midpoint estimate, or an absent value for empty input. Under rounding to nearest
            /// with gradual underflow, even a subnormal midpoint rounds once.
            pub fn midpoint_estimate(&self) -> Option<$float> {
                self.estimates().map(|(a, b)| a.midpoint(b))
            }

            /// Native estimate of the half-width, or `None` for empty.
            /// Taking the midpoint of the upper and negated lower endpoints keeps the
            /// full finite range representable. With gradual underflow and rounding
            /// to nearest, a subnormal half-width rounds once, with ties to even.
            /// This estimate supplies no outward rounding guarantee.
            #[inline]
            pub fn radius_estimate(&self) -> Option<$float> {
                self.estimates().map(|(lo, hi)| (-lo).midpoint(hi))
            }

            /// Reject any nonfinite candidate, otherwise select the outermost estimates by bit
            /// order. An empty slice gives an empty proposal.
            fn collect(values: &[$float]) -> Result<Self, IntervalError> {
                let mut range: Option<(u64, u64)> = None;
                for value in values {
                    let bits = $format
                        .finite(u64::from(value.to_bits()))
                        .map_err(|_| IntervalError::Overflow)?;
                    range = Some(match range {
                        None => (bits, bits),
                        Some((a, b)) => (
                            if $format.compare(bits, a) == Ordering::Less {
                                bits
                            } else {
                                a
                            },
                            if $format.compare(bits, b) == Ordering::Greater {
                                bits
                            } else {
                                b
                            },
                        ),
                    });
                }
                match range {
                    None => Ok(Self::empty()),
                    // Every candidate passed finite validation before selection.
                    Some((a, b)) => Ok(Self::from_ordered_bits(a as $bits, b as $bits)),
                }
            }

            /// Native sum estimates, with no outward-rounding claim.
            pub fn add(&self, other: &Self) -> Result<Self, IntervalError> {
                match (self.estimates(), other.estimates()) {
                    (Some((a, b)), Some((c, d))) => Self::collect(&[a + c, b + d]),
                    _ => Ok(Self::empty()),
                }
            }

            /// Native difference estimates, with no outward-rounding claim.
            pub fn sub(&self, other: &Self) -> Result<Self, IntervalError> {
                match (self.estimates(), other.estimates()) {
                    (Some((a, b)), Some((c, d))) => Self::collect(&[a - d, b - c]),
                    _ => Ok(Self::empty()),
                }
            }

            /// Negated endpoint estimates, remaining non-authoritative.
            pub fn neg(&self) -> Self {
                match self.estimates() {
                    None => Self::empty(),
                    Some((a, b)) => Self::new(-b, -a).expect("finite ordered negation"),
                }
            }

            /// Native four-corner product estimates.
            pub fn mul(&self, other: &Self) -> Result<Self, IntervalError> {
                match (self.estimates(), other.estimates()) {
                    (Some((a, b)), Some((c, d))) => Self::collect(&[a * c, a * d, b * c, b * d]),
                    _ => Ok(Self::empty()),
                }
            }

            /// Native four-corner quotient estimates. A denominator spanning
            /// zero returns [`IntervalError::ContainsZero`] even for an empty
            /// numerator. This check uses stored bits. A nonzero subnormal
            /// divisor can still act as zero in native arithmetic, in which
            /// case a nonfinite quotient gives [`IntervalError::Overflow`].
            pub fn div(&self, other: &Self) -> Result<Self, IntervalError> {
                if let Some((a, b)) = other.estimates() {
                    if $format.compare(u64::from(a.to_bits()), 0) != Ordering::Greater
                        && $format.compare(u64::from(b.to_bits()), 0) != Ordering::Less
                    {
                        return Err(IntervalError::ContainsZero);
                    }
                }
                match (self.estimates(), other.estimates()) {
                    (Some((a, b)), Some((c, d))) => Self::collect(&[a / c, a / d, b / c, b / d]),
                    _ => Ok(Self::empty()),
                }
            }

            /// Multiply by the finite scale, then add the finite offset in a second rounded
            /// operation. A nonfinite intermediate product fails even if the mathematical
            /// sum would fit. Scalar validation precedes empty propagation.
            pub fn affine(&self, scale: $float, offset: $float) -> Result<Self, IntervalError> {
                let scale = Self::point(scale)?;
                let offset = Self::point(offset)?;
                self.mul(&scale)?.add(&offset)
            }
        }

        #[cfg(feature = "serde")]
        impl serde::Serialize for $name {
            /// Encode the optional pair of endpoint bit patterns at the proposal’s native width.
            fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
                self.estimates()
                    .map(|(a, b)| (a.to_bits(), b.to_bits()))
                    .serialize(serializer)
            }
        }

        #[cfg(feature = "serde")]
        impl<'de> serde::Deserialize<'de> for $name {
            /// Validate finiteness and order at the receiving width, canonicalizing both zero signs.
            fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
                match Option::<($bits, $bits)>::deserialize(deserializer)? {
                    None => Ok(Self::empty()),
                    Some((a, b)) => Self::new(<$float>::from_bits(a), <$float>::from_bits(b)),
                }
                .map_err(serde::de::Error::custom)
            }
        }
    };
}

proposal!(F32ProposalInterval, f32, u32, BINARY32);
proposal!(F64ProposalInterval, f64, u64, BINARY64);
