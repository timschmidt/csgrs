//! Test adapters for principal operations, classifications and per-callback predicate receipts.
#![allow(dead_code)]

#[macro_use]
#[path = "../../src/test_macros.rs"]
mod test_macros;

mod scalars;
#[allow(unused_imports)]
pub(crate) use scalars::*;

/// A principal operation's value with the certainty of the policy that ran it.
#[derive(Debug)]
pub(crate) struct Outcome<T> {
    /// Successful payload or classification, including a typed uncertainty reason.
    pub(crate) value: T,
    /// Weakest Hypercurve predicate observation recorded during this callback.
    pub(crate) certainty: hypercurve::CurveCertainty,
}

impl<T> Outcome<T> {
    /// Extract only the payload for assertions that do not check numerical certainty.
    pub(crate) fn into_value(self) -> T {
        self.value
    }

    /// Project a completed fixture value, for example into its `Curve2` carrier. The function
    /// copies the original receipt, so the projection must perform no new predicate decisions.
    pub(crate) fn map<U>(self, map: impl FnOnce(T) -> U) -> Outcome<U> {
        Outcome {
            value: map(self.value),
            certainty: self.certainty,
        }
    }
}

/// Runs an exact principal operation under `policy` through
/// [`hypercurve::evaluate_under`], keeping its certainty.
pub(crate) fn under<T, E>(
    policy: &hypercurve::PredicatePolicy,
    evaluate: impl FnOnce() -> Result<T, E>,
) -> Result<Outcome<T>, E> {
    let provisional = hypercurve::evaluate_under(*policy, evaluate);
    let certainty = provisional.certainty();
    provisional
        .into_unverified()
        .map(|value| Outcome { value, certainty })
}

/// Test assertion for the recorded predicate certainty of a completed operation.
pub(crate) trait IntoCertified<T> {
    /// Return the payload, panicking if any terminal approximation was consumed.
    fn into_certified(self) -> T;
}

impl<T> IntoCertified<T> for Outcome<T> {
    /// Assert that this callback's receipt is certified before moving out its value.
    fn into_certified(self) -> T {
        assert_eq!(self.certainty, hypercurve::CurveCertainty::Certified);
        self.value
    }
}

/// Runs an exact principal operation under `policy`, discarding certainty,
/// for assertions about the payload or error alone.
pub(crate) fn under_value<T, E>(
    policy: &hypercurve::PredicatePolicy,
    evaluate: impl FnOnce() -> Result<T, E>,
) -> Result<T, E> {
    under(policy, evaluate).map(Outcome::into_value)
}

/// Runs an exact principal query under `policy`, keeping an undecided
/// predicate or other blocker as `Classification::Uncertain`. Invalid inputs retain their
/// complete error. This projection discards the blocker’s operation and family context.
pub(crate) fn under_classified_result<T>(
    policy: &hypercurve::PredicatePolicy,
    evaluate: impl FnOnce() -> hypercurve::ExactCurveResult<T>,
) -> hypercurve::ExactCurveResult<hypercurve::Classification<T>> {
    match under_value(policy, evaluate) {
        Ok(value) => Ok(hypercurve::Classification::Decided(value)),
        Err(hypercurve::ExactCurveError::Blocked(blocker)) => {
            Ok(hypercurve::Classification::Uncertain(blocker.reason()))
        }
        Err(error) => Err(error),
    }
}

/// Runs an exact principal predicate under `policy` as a classification.
///
/// The predicate's inputs are valid by construction, so an invalid-state
/// error is a test failure.
pub(crate) fn under_classified<T>(
    policy: &hypercurve::PredicatePolicy,
    evaluate: impl FnOnce() -> hypercurve::ExactCurveResult<T>,
) -> hypercurve::Classification<T> {
    under_classified_result(policy, evaluate)
        .unwrap_or_else(|error| panic!("exact predicate rejected its input: {error:?}"))
}

/// Runs an exact principal query under `policy`, keeping its certainty and
/// any blocker as `Classification::Uncertain` with its reason. Invalid input returns
/// the original error, without a receipt.
pub(crate) fn under_outcome_classified<T>(
    policy: &hypercurve::PredicatePolicy,
    evaluate: impl FnOnce() -> hypercurve::ExactCurveResult<T>,
) -> hypercurve::ExactCurveResult<Outcome<hypercurve::Classification<T>>> {
    let provisional = hypercurve::evaluate_under(*policy, evaluate);
    let certainty = provisional.certainty();
    let result = provisional.into_unverified();
    match result {
        Ok(value) => Ok(Outcome {
            value: hypercurve::Classification::Decided(value),
            certainty,
        }),
        Err(hypercurve::ExactCurveError::Blocked(blocker)) => Ok(Outcome {
            value: hypercurve::Classification::Uncertain(blocker.reason()),
            certainty,
        }),
        Err(error) => Err(error),
    }
}

/// Runs an exact principal predicate under `policy`, keeping its certainty
/// and an undecided predicate as `Classification::Uncertain`.
///
/// The predicate's inputs are valid by construction, so an invalid-state
/// error is a test failure.
pub(crate) fn under_outcome_classification<T>(
    policy: &hypercurve::PredicatePolicy,
    evaluate: impl FnOnce() -> hypercurve::ExactCurveResult<T>,
) -> Outcome<hypercurve::Classification<T>> {
    under_outcome_classified(policy, evaluate)
        .unwrap_or_else(|error| panic!("exact predicate rejected its input: {error:?}"))
}

/// The decided value of a test classification. Uncertainty fails the test at
/// the caller, naming its reason.
#[track_caller]
pub(crate) fn decided<T>(classification: hypercurve::Classification<T>) -> T {
    match classification {
        hypercurve::Classification::Decided(value) => value,
        hypercurve::Classification::Uncertain(reason) => {
            panic!("unexpected uncertainty: {reason:?}")
        }
    }
}

/// [`decided`] of a successful result; an error fails the test at the caller.
#[track_caller]
pub(crate) fn decided_ok<T, E: std::fmt::Debug>(
    result: Result<hypercurve::Classification<T>, E>,
) -> T {
    match result {
        Ok(classification) => decided(classification),
        Err(error) => panic!("unexpected error: {error:?}"),
    }
}
