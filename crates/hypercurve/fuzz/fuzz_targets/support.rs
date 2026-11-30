//! Helpers shared by the Hypercurve fuzz targets.

use hypercurve::PredicatePolicy;

/// Evaluate under the requested predicate policy and return the callback
/// value. This drops the certainty receipt, including any consumed terminal.
#[allow(dead_code)]
pub fn under<T>(policy: &PredicatePolicy, operation: impl FnOnce() -> T) -> T {
    hypercurve::evaluate_under(*policy, operation).into_unverified()
}

/// Runs a principal exact operation under `policy`, keeping its value only
/// when it succeeded and every decision behind it was certified.
#[allow(dead_code)]
pub fn certified_under<T, E>(
    policy: &PredicatePolicy,
    operation: impl FnOnce() -> Result<T, E>,
) -> Option<T> {
    hypercurve::evaluate_under(*policy, operation)
        .certified()?
        .ok()
}

/// Return a plain callback value under the chosen policy, discarding the
/// enclosing receipt just as [`under`] does.
#[allow(dead_code)]
pub fn under_value<T>(policy: &PredicatePolicy, operation: impl FnOnce() -> T) -> T {
    under(policy, operation)
}

/// Map a successful query to a decided value and a blocked query to its
/// uncertainty reason. Other errors propagate. A decided value can depend
/// on a terminal when the supplied policy permits approximation.
#[allow(dead_code)]
pub fn under_classified_result<T>(
    policy: &PredicatePolicy,
    operation: impl FnOnce() -> hypercurve::ExactCurveResult<T>,
) -> hypercurve::ExactCurveResult<hypercurve::Classification<T>> {
    match under(policy, operation) {
        Ok(value) => Ok(hypercurve::Classification::Decided(value)),
        Err(hypercurve::ExactCurveError::Blocked(blocker)) => {
            Ok(hypercurve::Classification::Uncertain(blocker.reason()))
        }
        Err(error) => Err(error),
    }
}

/// [`under_classified_result`] for queries that formerly also reported
/// their certainty; the value is unverified outside STRICT.
#[allow(dead_code)]
pub fn under_outcome_classified<T>(
    policy: &PredicatePolicy,
    operation: impl FnOnce() -> hypercurve::ExactCurveResult<T>,
) -> hypercurve::ExactCurveResult<hypercurve::Classification<T>> {
    under_classified_result(policy, operation)
}

/// Runs an exact principal predicate under `policy` as a classification.
///
/// The caller supplies inputs valid by construction. An error other than a
/// typed blocker panics so the fuzzer can retain the failing input.
#[allow(dead_code)]
pub fn under_classified<T>(
    policy: &PredicatePolicy,
    operation: impl FnOnce() -> hypercurve::ExactCurveResult<T>,
) -> hypercurve::Classification<T> {
    under_classified_result(policy, operation)
        .unwrap_or_else(|error| panic!("exact predicate rejected its input: {error:?}"))
}

/// Runs an exact principal predicate under `policy`, keeping an undecided
/// predicate as `Classification::Uncertain`.
#[allow(dead_code)]
pub fn under_outcome_classification<T>(
    policy: &PredicatePolicy,
    operation: impl FnOnce() -> hypercurve::ExactCurveResult<T>,
) -> hypercurve::Classification<T> {
    under_classified(policy, operation)
}
