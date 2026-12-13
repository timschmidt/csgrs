//! Assertions for fixtures whose expected result requires a certified decision.

use hyperlimit::{Certainty, PredicateOutcome};

/// Extract the value after checking its qualification. A terminal approximation
/// or unresolved predicate fails the fixture and prints the full outcome.
#[track_caller]
pub fn certified<T: core::fmt::Debug>(outcome: PredicateOutcome<T>) -> T {
    match outcome {
        PredicateOutcome::Decided {
            value,
            certainty: Certainty::Exact | Certainty::Filtered,
            ..
        } => value,
        other => panic!("expected a certified decision, got {other:?}"),
    }
}
