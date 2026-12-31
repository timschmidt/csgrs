//! Closed real enclosures with explicit unbounded ends, never infinite members.
#[cfg(feature = "dyadic")]
mod dyadic_overlap;

use crate::{IntervalError, SignSet};

/// Restrict certified finite interval backends to implementations in this crate.
mod sealed {
    /// Implemented only for the supported finite real carriers.
    pub trait Sealed {
        /// Reject a second component unless this backend can certify the stored order.
        #[cfg(all(feature = "serde", feature = "dyadic"))]
        fn validate_split_replay<E: serde::de::Error>(
            _pair: &[super::ExtendedInterval<Self>; 2],
        ) -> Result<(), E>
        where
            Self: super::FiniteRealInterval + Sized,
        {
            Err(E::custom("two-component sets require dyadic intervals"))
        }
    }
}
/// A sealed finite real-interval backend. Integer sets and proposals are excluded.
///
/// Downstream types cannot claim certified endpoint semantics through this trait.
/// ```compile_fail
/// use hyperinterval::{FiniteRealInterval,SignSet};
/// struct Forged;
/// impl FiniteRealInterval for Forged {
///     fn is_empty(&self)->bool { false }
///     fn is_singleton(&self)->bool { true }
///     fn signs(&self)->SignSet { SignSet::Zero }
/// }
/// ```
pub trait FiniteRealInterval: sealed::Sealed {
    /// Whether the finite real set is empty.
    fn is_empty(&self) -> bool;
    /// Whether the finite real set contains exactly one point.
    fn is_singleton(&self) -> bool;
    /// Possible signs of represented real members.
    fn signs(&self) -> SignSet;
}
/// Delegate the three set queries to an enabled concrete backend.
macro_rules! backend {
    ($feature:literal,$ty:ty) => {
        #[cfg(feature=$feature)]
        impl FiniteRealInterval for $ty {
            /// Delegate empty-set detection to the finite carrier.
            fn is_empty(&self) -> bool {
                self.is_empty()
            }
            /// Use the carrier's exact single-member query.
            fn is_singleton(&self) -> bool {
                self.is_singleton()
            }
            /// Return the carrier's member sign set.
            fn signs(&self) -> SignSet {
                self.signs()
            }
        }
    };
}
#[cfg(feature = "rational")]
impl sealed::Sealed for crate::RationalInterval {}
#[cfg(feature = "float-enclosure")]
impl sealed::Sealed for crate::F32Enclosure {}
#[cfg(feature = "float-enclosure")]
impl sealed::Sealed for crate::F64Enclosure {}
#[cfg(feature = "dyadic")]
impl sealed::Sealed for crate::DyadicInterval {
    /// Compare the inner ends exactly without aligning both components to one grid.
    /// Parsing limits remain the caller's responsibility.
    #[cfg(feature = "serde")]
    fn validate_split_replay<E: serde::de::Error>(
        [left, right]: &[ExtendedInterval<Self>; 2],
    ) -> Result<(), E> {
        let mut budget = crate::DyadicBudget::new(u64::MAX, u64::MAX);
        if left
            .strictly_left_of(right, &mut budget)
            .map_err(E::custom)?
        {
            Ok(())
        } else {
            Err(E::custom(
                "split components must be nonempty, sorted and strictly disjoint",
            ))
        }
    }
}

backend!("rational", crate::RationalInterval);
backend!("dyadic", crate::DyadicInterval);
backend!("float-enclosure", crate::F32Enclosure);
backend!("float-enclosure", crate::F64Enclosure);
#[cfg(feature = "fixed")]
impl<T: crate::FixedEndpoint, const F: u32> sealed::Sealed for crate::FixedInterval<T, F> {}
#[cfg(feature = "fixed")]
impl<T: crate::FixedEndpoint, const F: u32> FiniteRealInterval for crate::FixedInterval<T, F> {
    /// Delegate to the fixed-grid empty-state query.
    fn is_empty(&self) -> bool {
        self.is_empty()
    }
    /// Check equality of the stored fixed-grid bounds.
    fn is_singleton(&self) -> bool {
        self.is_singleton()
    }
    /// Classify the possible signs on the fixed grid.
    fn signs(&self) -> SignSet {
        self.signs()
    }
}

/// Owned state and wire tag for a connected set of finite real values.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
enum State<I> {
    /// No real members.
    Empty,
    /// Bounded nonempty set after ingress.
    Finite(
        /// Backend interval with closed ends.
        I,
    ),
    /// Closed leftward ray.
    Below(
        /// Singleton upper endpoint.
        I,
    ),
    /// Closed rightward ray.
    Above(
        /// Singleton lower endpoint.
        I,
    ),
    /// Every real value.
    Entire,
}

/// An empty, finite, one-sided unbounded, or entire closed real enclosure.
/// Finite ends are included; infinity is a bound direction, never a member.
/// Ray bounds must be singleton intervals. Construction and replay validate
/// that invariant through the sealed finite backend.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ExtendedInterval<I: FiniteRealInterval> {
    /// Validated shape returned by the constructors or reconstructed on replay.
    state: State<I>,
}

/// Borrowed inspection of an extended interval. A view is not a constructor.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ExtendedIntervalView<'a, I> {
    /// The empty set.
    Empty,
    /// A nonempty finite interval.
    Finite(
        /// Borrowed finite interval.
        &'a I,
    ),
    /// All real values at or below this singleton upper bound.
    Below(
        /// Borrowed singleton upper endpoint.
        &'a I,
    ),
    /// All real values at or above this singleton lower bound.
    Above(
        /// Borrowed singleton lower endpoint.
        &'a I,
    ),
    /// All real values.
    Entire,
}
impl<I: FiniteRealInterval> ExtendedInterval<I> {
    /// Canonical empty real set.
    pub const fn empty() -> Self {
        Self {
            state: State::Empty,
        }
    }
    /// Entire real line, with no infinite members.
    pub const fn entire() -> Self {
        Self {
            state: State::Entire,
        }
    }
    /// Adopts the exact finite carrier, canonicalizing its empty state.
    pub fn from_finite(range: I) -> Self {
        if range.is_empty() {
            Self::empty()
        } else {
            Self {
                state: State::Finite(range),
            }
        }
    }
    /// Closed ray at or below a finite singleton; empty/nonpoint bounds fail.
    pub fn below(upper: I) -> Result<Self, IntervalError> {
        if !upper.is_singleton() {
            return Err(IntervalError::NonSingletonEndpoint);
        }
        Ok(Self {
            state: State::Below(upper),
        })
    }
    /// Closed ray at or above a finite singleton; empty/nonpoint bounds fail.
    pub fn above(lower: I) -> Result<Self, IntervalError> {
        if !lower.is_singleton() {
            return Err(IntervalError::NonSingletonEndpoint);
        }
        Ok(Self {
            state: State::Above(lower),
        })
    }
    /// Whether no real members are represented.
    pub fn is_empty(&self) -> bool {
        matches!(self.state, State::Empty)
    }
    /// Whether all real values are represented.
    pub fn is_entire(&self) -> bool {
        matches!(self.state, State::Entire)
    }
    /// Whether exactly one real member is represented.
    pub fn is_singleton(&self) -> bool {
        matches!(&self.state,State::Finite(x) if x.is_singleton())
    }
    /// Borrowed nonempty finite carrier; inspect `view` to distinguish other states.
    pub fn as_finite(&self) -> Option<&I> {
        if let State::Finite(x) = &self.state {
            Some(x)
        } else {
            None
        }
    }
    /// Explicit finite/unbounded/empty state inspection.
    pub fn view(&self) -> ExtendedIntervalView<'_, I> {
        match &self.state {
            State::Empty => ExtendedIntervalView::Empty,
            State::Finite(x) => ExtendedIntervalView::Finite(x),
            State::Below(x) => ExtendedIntervalView::Below(x),
            State::Above(x) => ExtendedIntervalView::Above(x),
            State::Entire => ExtendedIntervalView::Entire,
        }
    }
    /// Possible signs of real members; this is not a scalar equality decision.
    pub fn signs(&self) -> SignSet {
        match &self.state {
            State::Empty => SignSet::Empty,
            State::Entire => SignSet::Mixed,
            State::Finite(x) => x.signs(),
            State::Below(x) => {
                if x.signs().contains_positive() {
                    SignSet::Mixed
                } else {
                    x.signs().union(SignSet::Negative)
                }
            }
            State::Above(x) => {
                if x.signs().contains_negative() {
                    SignSet::Mixed
                } else {
                    x.signs().union(SignSet::Positive)
                }
            }
        }
    }
}
#[cfg(feature = "serde")]
impl<I: FiniteRealInterval + serde::Serialize> serde::Serialize for ExtendedInterval<I> {
    /// Write the state tag and its backend interval, if present.
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        self.state.serialize(serializer)
    }
}
#[cfg(feature = "serde")]
impl<'de, I: FiniteRealInterval + serde::Deserialize<'de>> serde::Deserialize<'de>
    for ExtendedInterval<I>
{
    /// Reconstruct through the checked constructors, including singleton ray validation.
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        use serde::de::Error;
        match State::<I>::deserialize(deserializer)? {
            State::Empty => Ok(Self::empty()),
            State::Entire => Ok(Self::entire()),
            State::Finite(x) => Ok(Self::from_finite(x)),
            State::Below(x) => Self::below(x).map_err(D::Error::custom),
            State::Above(x) => Self::above(x).map_err(D::Error::custom),
        }
    }
}
