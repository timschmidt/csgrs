//! Ordered endpoint pairs and the shared set operations for finite scalar carriers.

#[cfg(any(
    feature = "integer",
    feature = "fixed",
    feature = "rational",
    feature = "dyadic",
    feature = "float-enclosure"
))]
use crate::{IntervalError, SignSet};

/// Endpoints of one nonempty interval. Callers supply a total order on their
/// admitted values, even for types such as Rational that implement PartialOrd.
/// A carrier stores emptiness separately and defines what lies between the endpoints.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) struct Bounds<T> {
    /// Included lower endpoint.
    lower: T,
    /// Included upper endpoint.
    upper: T,
}

impl<T: PartialOrd> Bounds<T> {
    #[cfg(any(
        feature = "integer",
        feature = "fixed",
        feature = "rational",
        feature = "dyadic",
        feature = "float-enclosure"
    ))]
    /// Reject `lower > upper` within the admitted total order. Callers using
    /// partial comparisons must exclude unordered inputs before this check.
    pub(crate) fn new(lower: T, upper: T) -> Result<Self, IntervalError> {
        if lower > upper {
            Err(IntervalError::ReversedEndpoints)
        } else {
            Ok(Self { lower, upper })
        }
    }

    #[cfg(any(
        feature = "integer",
        feature = "fixed",
        feature = "rational",
        feature = "dyadic",
        feature = "float-enclosure"
    ))]
    /// Use the same value for both bounds of a singleton.
    pub(crate) fn point(value: T) -> Self
    where
        T: Clone,
    {
        Self {
            lower: value.clone(),
            upper: value,
        }
    }

    /// Move out the included lower and upper endpoints, in order.
    pub(crate) fn endpoints(self) -> (T, T) {
        (self.lower, self.upper)
    }

    #[cfg(any(feature = "rational", feature = "dyadic"))]
    /// Borrow both endpoints together, preserving their order without cloning.
    pub(crate) fn as_refs(&self) -> Bounds<&T> {
        Bounds {
            lower: &self.lower,
            upper: &self.upper,
        }
    }

    /// Store endpoints in the order established by the caller’s construction or validation.
    #[cfg(any(
        feature = "dyadic",
        feature = "integer",
        feature = "fixed",
        feature = "rational",
        feature = "float-proposal",
        feature = "float-enclosure"
    ))]
    pub(crate) fn ordered(lower: T, upper: T) -> Self {
        Self { lower, upper }
    }
}

#[cfg(feature = "rational")]
impl<T: Clone> Bounds<&T> {
    /// Clone each borrowed endpoint into an independently owned pair.
    pub(crate) fn cloned(self) -> Bounds<T> {
        Bounds {
            lower: self.lower.clone(),
            upper: self.upper.clone(),
        }
    }
}

#[cfg(any(
    feature = "integer",
    feature = "fixed",
    feature = "rational",
    feature = "dyadic",
    feature = "float-enclosure"
))]
impl<T: Copy + PartialOrd> Bounds<T> {
    /// Test endpoint equality in the admitted order.
    pub(crate) fn is_singleton(self) -> bool {
        self.lower == self.upper
    }

    /// Take the pointwise minimum of two independent inputs. Monotonicity pairs like endpoints.
    pub(crate) fn min_image(self, other: Self) -> Self {
        Self {
            lower: if self.lower <= other.lower {
                self.lower
            } else {
                other.lower
            },
            upper: if self.upper <= other.upper {
                self.upper
            } else {
                other.upper
            },
        }
    }

    /// Take the pointwise maximum of two independent inputs. Monotonicity pairs like endpoints.
    pub(crate) fn max_image(self, other: Self) -> Self {
        Self {
            lower: if self.lower >= other.lower {
                self.lower
            } else {
                other.lower
            },
            upper: if self.upper >= other.upper {
                self.upper
            } else {
                other.upper
            },
        }
    }

    /// Test membership in the closed interval, including either endpoint.
    pub(crate) fn contains(self, value: T) -> bool {
        self.lower <= value && value <= self.upper
    }

    /// Return the outermost endpoints, including any gap between the operands.
    pub(crate) fn hull(self, other: Self) -> Self {
        Self {
            lower: if self.lower <= other.lower {
                self.lower
            } else {
                other.lower
            },
            upper: if self.upper >= other.upper {
                self.upper
            } else {
                other.upper
            },
        }
    }

    /// Return the common closed interval, including a singleton at a shared endpoint.
    pub(crate) fn intersection(self, other: Self) -> Option<Self> {
        Self::new(
            if self.lower >= other.lower {
                self.lower
            } else {
                other.lower
            },
            if self.upper <= other.upper {
                self.upper
            } else {
                other.upper
            },
        )
        .ok()
    }

    /// Collect the negative, zero and positive signs present relative to the supplied exact zero.
    pub(crate) fn signs(self, zero: T) -> SignSet {
        let mut signs = SignSet::Empty;
        if self.lower < zero {
            signs = signs.union(SignSet::Negative);
        }
        if self.contains(zero) {
            signs = signs.union(SignSet::Zero);
        }
        if self.upper > zero {
            signs = signs.union(SignSet::Positive);
        }
        signs
    }
}

#[cfg(any(
    feature = "integer",
    feature = "fixed",
    feature = "rational",
    feature = "float-enclosure"
))]
impl<T: Copy + PartialOrd> Bounds<T> {
    /// Test containment, allowing equal endpoints.
    pub(crate) fn subset(self, other: Self) -> bool {
        other.lower <= self.lower && self.upper <= other.upper
    }

    /// Require both endpoints to lie strictly between the outer endpoints.
    pub(crate) fn interior_subset(self, other: Self) -> bool {
        other.lower < self.lower && self.upper < other.upper
    }

    /// Test strict separation with this interval entirely before the other.
    pub(crate) fn left_of(self, other: Self) -> bool {
        self.upper < other.lower
    }
}

/// Generate set queries and binary images for integer and fixed-point storage,
/// including their empty-set rules. An optional attribute tunes the intersection implementation.
#[cfg(any(feature = "integer", feature = "fixed"))]
macro_rules! set_relations {
    ($(#[$intersection_attribute:meta])*) => {
        /// Whether this set is empty.
        pub fn is_empty(&self) -> bool {
            self.bounds.is_none()
        }

        /// Whether the set has exactly one member.
        pub fn is_singleton(&self) -> bool {
            self.bounds.is_some_and(|bounds| bounds.is_singleton())
        }

        /// Exact endpoint pair, or `None` for the empty set.
        pub fn bounds(&self) -> Option<(I, I)> {
            self.bounds.map(|b| b.endpoints())
        }

        /// Exact lower endpoint, or `None` for the empty set.
        pub fn lower(&self) -> Option<I> {
            self.bounds().map(|b| b.0)
        }

        /// Exact upper endpoint, or `None` for the empty set.
        pub fn upper(&self) -> Option<I> {
            self.bounds().map(|b| b.1)
        }

        /// Whether the set contains the given endpoint value (lattice bits for fixed).
        pub fn contains_point(&self, point: I) -> bool {
            self.bounds.is_some_and(|b| b.contains(point))
        }

        /// Set inclusion. Empty is a subset of every set.
        pub fn subset_of(&self, other: &Self) -> bool {
            match (self.bounds, other.bounds) {
                (None, _) => true,
                (Some(_), None) => false,
                (Some(a), Some(b)) => a.subset(b),
            }
        }

        /// Strict endpoint inclusion in the real interior of `other`.
        ///
        /// Empty is included in every interior. For integer ranges this is
        /// the real endpoint interior, not the discrete-topology interior.
        pub fn interior_subset_of(&self, other: &Self) -> bool {
            match (self.bounds, other.bounds) {
                (None, _) => true,
                (Some(_), None) => false,
                (Some(a), Some(b)) => a.interior_subset(b),
            }
        }

        /// Whether every member lies strictly left of `other`, with both nonempty.
        pub fn strictly_left_of(&self, other: &Self) -> bool {
            match (self.bounds, other.bounds) {
                (Some(a), Some(b)) => a.left_of(b),
                _ => false,
            }
        }

        /// Whether the sets share no point. Empty is disjoint from itself.
        pub fn disjoint(&self, other: &Self) -> bool {
            match (self.bounds, other.bounds) {
                (Some(a), Some(b)) => a.left_of(b) || b.left_of(a),
                _ => true,
            }
        }

        /// Whether the sets share at least one point, including a common endpoint.
        pub fn overlaps(&self, other: &Self) -> bool {
            !self.disjoint(other)
        }

        /// Smallest interval of this family containing both sets.
        pub fn hull(&self, other: &Self) -> Self {
            Self {
                bounds: match (self.bounds, other.bounds) {
                    (Some(a), Some(b)) => Some(a.hull(b)),
                    (a, b) => a.or(b),
                },
            }
        }

        /// Exact image of `min(x, y)` for independently chosen members.
        /// Either empty operand gives empty; no domain points are discarded.
        pub fn min_image(&self, other: &Self) -> Self {
            Self {
                bounds: match (self.bounds, other.bounds) {
                    (Some(a), Some(b)) => Some(a.min_image(b)),
                    _ => None,
                },
            }
        }

        /// Exact image of `max(x, y)` for independently chosen members.
        /// Either empty operand gives empty; this differs from hull.
        pub fn max_image(&self, other: &Self) -> Self {
            Self {
                bounds: match (self.bounds, other.bounds) {
                    (Some(a), Some(b)) => Some(a.max_image(b)),
                    _ => None,
                },
            }
        }

        /// Exact intersection; disjoint intervals produce explicit empty.
        $(#[$intersection_attribute])*
        pub fn intersection(&self, other: &Self) -> Self {
            Self {
                bounds: match (self.bounds, other.bounds) {
                    (Some(a), Some(b)) => a.intersection(b),
                    _ => None,
                },
            }
        }

        /// Signs of all represented members; no scalar predicate is decided.
        pub fn signs(&self) -> crate::SignSet {
            self.bounds
                .map_or(crate::SignSet::Empty, |b| b.signs(I::ZERO))
        }
    };
}

#[cfg(any(feature = "integer", feature = "fixed"))]
/// Share empty-aware set operations between integer ranges and fixed-point intervals.
pub(crate) use set_relations;

/// Compute the rounded lattice midpoint from an unsigned endpoint distance. For
/// an odd distance the rounding mode selects the lower or upper neighbor.
#[cfg(any(feature = "integer", feature = "fixed"))]
macro_rules! lattice_midpoint {
    ($lower:expr, $upper:expr, $rounding:expr, $endpoint:ty) => {{
        let lower = $lower;
        let upper = $upper;
        let rounding = $rounding;
        let width = upper.abs_diff(lower);
        // Half of the maximum unsigned distance fits the signed
        // endpoint, and the sum is between lower and upper.
        // These additions cannot wrap: both rounded choices lie in the bounds.
        let floor = lower.wrapping_add((width / 2) as $endpoint);
        let increment = width % 2 != 0
            && match rounding {
                crate::MidpointRounding::Floor => false,
                crate::MidpointRounding::Ceiling => true,
                crate::MidpointRounding::NearestTiesEven => floor % 2 != 0,
            };
        floor.wrapping_add(<$endpoint>::from(increment))
    }};
}
#[cfg(any(feature = "integer", feature = "fixed"))]
/// Apply the requested rounding rule even across the full signed endpoint range.
pub(crate) use lattice_midpoint;
