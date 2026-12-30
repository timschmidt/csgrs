//! Decided-or-uncertain outcomes of exact computations.
//!
//! Branching code consults a value only after its sign or order relation is
//! decided; an undecided step keeps the reason it could not be decided.

use std::cmp::Ordering;
use triomphe::Arc;

use hyperlimit::{PredicateOutcome, PredicateRefinement};

/// Extract a certified comparison or retain its refinement request and stage.
/// Callers must disable approximate terminals before comparing. This projection
/// discards the certainty and stage of a decided result.
pub(crate) fn certified_ordering(
    outcome: PredicateOutcome<Ordering>,
) -> Result<Ordering, PredicateRefinement> {
    match outcome {
        PredicateOutcome::Decided { value, .. } => Ok(value),
        PredicateOutcome::Unknown { needed, stage } => Err(PredicateRefinement { needed, stage }),
    }
}

/// Unwraps a decided [`Classification`], or returns its uncertainty, unchanged,
/// from the enclosing function.
///
/// - `decided!(value)` returns `Classification::Uncertain(reason)`;
/// - `decided!(value, Ok)` returns `Ok(Classification::Uncertain(reason))`.
///
/// This is an exact pass-through and expands to the same `match` written by
/// hand. The uncertainty reason is neither mapped nor inspected, and nothing
/// runs between evaluating `value` and returning. An arm that does any of
/// these, such as one that treats `BudgetExhausted` specially, stays a
/// hand-written `match`.
///
/// ```
/// use hypersolve::classification::{Classification, UncertaintyReason};
///
/// fn halved(value: Classification<i32>) -> Result<Classification<i32>, ()> {
///     let value = hypersolve::decided!(value, Ok);
///     Ok(Classification::Decided(value / 2))
/// }
///
/// assert_eq!(halved(Classification::Decided(8)), Ok(Classification::Decided(4)));
/// assert_eq!(
///     halved(Classification::Uncertain(UncertaintyReason::RealSign)),
///     Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
/// );
/// ```
#[macro_export]
macro_rules! decided {
    ($classification:expr $(,)?) => {
        match $classification {
            $crate::classification::Classification::Decided(value) => value,
            $crate::classification::Classification::Uncertain(reason) => {
                return $crate::classification::Classification::Uncertain(reason);
            }
        }
    };
    ($classification:expr, $wrap:path $(,)?) => {
        match $classification {
            $crate::classification::Classification::Decided(value) => value,
            $crate::classification::Classification::Uncertain(reason) => {
                return $wrap($crate::classification::Classification::Uncertain(reason));
            }
        }
    };
}

/// Result of a classification step.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Classification<T> {
    /// The classification was decided.
    Decided(
        /// Value returned by the deciding operation under its active policy.
        T,
    ),
    /// The active policy could not decide the classification.
    Uncertain(
        /// Typed reason the operation could not supply a value.
        UncertaintyReason,
    ),
}

/// Poll the active solver scope, including cancellation, without charging a
/// new promotion. Shortcuts must respect the same stop as field products.
#[inline]
pub(crate) fn check_arithmetic_work() -> Result<(), UncertaintyReason> {
    crate::work_budget::check_work().map_err(|_| UncertaintyReason::BudgetExhausted)
}

/// Reserve a single shared node. Observe cancellation again after
/// allocation so that an interrupted construction releases the node
/// and its child handles before the caller can cache or return it.
pub(crate) fn share_coefficient<T>(data: T) -> Result<Arc<T>, UncertaintyReason> {
    check_arithmetic_work()?;
    let owner = Arc::try_new(data).map_err(|_| UncertaintyReason::StorageUnavailable)?;
    check_arithmetic_work()?;
    Ok(owner)
}

/// Preserve a refused solver table or coefficient row on the same
/// uncertainty channel as a local workspace refusal. Only reservation
/// errors enter here, so no geometric blocker is reclassified.
pub fn coefficient_storage<T>(
    result: Result<T, std::collections::TryReserveError>,
) -> Classification<T> {
    match result {
        Ok(value) => Classification::Decided(value),
        Err(_) => Classification::Uncertain(UncertaintyReason::StorageUnavailable),
    }
}

impl<T> From<Result<T, UncertaintyReason>> for Classification<T> {
    /// Preserve the solver failure when a caller needs a classification.
    fn from(result: Result<T, UncertaintyReason>) -> Self {
        match result {
            Ok(value) => Self::Decided(value),
            Err(reason) => Self::Uncertain(reason),
        }
    }
}

impl<T> Classification<T> {
    /// Returns true when this classification contains a decided value.
    pub const fn is_decided(&self) -> bool {
        matches!(self, Self::Decided(_))
    }

    /// Returns true when this classification carries an explicit uncertainty reason.
    pub const fn is_uncertain(&self) -> bool {
        matches!(self, Self::Uncertain(_))
    }

    /// Whether a work limit or unavailable storage stopped this decision.
    pub const fn is_resource_failure(&self) -> bool {
        matches!(self, Self::Uncertain(reason) if reason.is_resource_failure())
    }

    /// Pair two completed classifications, keeping both values on success.
    /// When either failed, work exhaustion takes priority, followed by
    /// unavailable storage and unsupported input. Other failures retain the
    /// first available reason in argument order.
    ///
    /// ```
    /// use hypersolve::classification::{Classification::*, UncertaintyReason::*};
    ///
    /// assert_eq!(Decided(3).zip(Decided("root")), Decided((3, "root")));
    /// let missing = Uncertain::<i32>(Unsupported);
    /// let exhausted = Uncertain::<bool>(BudgetExhausted);
    /// assert_eq!(missing.zip(exhausted), Uncertain(BudgetExhausted));
    /// ```
    pub fn zip<U>(self, other: Classification<U>) -> Classification<(T, U)> {
        use UncertaintyReason::{BudgetExhausted, StorageUnavailable, Unsupported};
        match (self, other) {
            (Self::Decided(left), Classification::Decided(right)) => {
                Classification::Decided((left, right))
            }
            (Self::Uncertain(BudgetExhausted), _)
            | (_, Classification::Uncertain(BudgetExhausted)) => {
                Classification::Uncertain(BudgetExhausted)
            }
            (Self::Uncertain(StorageUnavailable), _)
            | (_, Classification::Uncertain(StorageUnavailable)) => {
                Classification::Uncertain(StorageUnavailable)
            }
            (Self::Uncertain(Unsupported), _) | (_, Classification::Uncertain(Unsupported)) => {
                Classification::Uncertain(Unsupported)
            }
            (Self::Uncertain(reason), _) | (_, Classification::Uncertain(reason)) => {
                Classification::Uncertain(reason)
            }
        }
    }

    /// Maps a decided value while preserving uncertainty unchanged.
    pub fn map<U, F>(self, f: F) -> Classification<U>
    where
        F: FnOnce(T) -> U,
    {
        match self {
            Self::Decided(value) => Classification::Decided(f(value)),
            Self::Uncertain(reason) => Classification::Uncertain(reason),
        }
    }
}

/// Reason an operation could not decide a branch.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum UncertaintyReason {
    /// A Real sign could not be proven under the active policy.
    RealSign,
    /// Predicate policy could not decide the branch.
    Predicate,
    /// Parameter ordering could not be decided.
    Ordering,
    /// The query lies on a boundary where the requested Real result is
    /// undefined, such as a denominator certified to vanish.
    Boundary,
    /// The requested operation is not supported by this slice.
    Unsupported,
    /// An operation limit or cancellation stopped a required proof.
    BudgetExhausted,
    /// Checked storage dimensions or a fallible allocation were unavailable.
    /// This does not assert that a configured work limit was reached.
    StorageUnavailable,
}

impl From<std::collections::TryReserveError> for UncertaintyReason {
    /// An overflowing or refused reservation says nothing about the
    /// caller's work budget or the existence of a geometric solution.
    fn from(_: std::collections::TryReserveError) -> Self {
        Self::StorageUnavailable
    }
}

impl UncertaintyReason {
    /// Whether this stop must remain retryable rather than becoming lasting
    /// evidence of undecidability or permission for an approximate terminal.
    pub const fn is_resource_failure(self) -> bool {
        matches!(self, Self::BudgetExhausted | Self::StorageUnavailable)
    }

    /// Distinguishes an undefined scalar quotient from an unresolved nonzero proof.
    pub fn from_real_division(error: hyperreal::Problem) -> Self {
        match error {
            hyperreal::Problem::DivideByZero => Self::Boundary,
            hyperreal::Problem::UnknownZero => Self::RealSign,
            _ => Self::Unsupported,
        }
    }
}

/// The sign of a product of two values with the given signs.
pub const fn product_sign(
    first: hyperreal::RealSign,
    second: hyperreal::RealSign,
) -> hyperreal::RealSign {
    use hyperreal::RealSign;
    match (first, second) {
        (RealSign::Zero, _) | (_, RealSign::Zero) => RealSign::Zero,
        (RealSign::Positive, RealSign::Positive) | (RealSign::Negative, RealSign::Negative) => {
            RealSign::Positive
        }
        (RealSign::Positive, RealSign::Negative) | (RealSign::Negative, RealSign::Positive) => {
            RealSign::Negative
        }
    }
}
