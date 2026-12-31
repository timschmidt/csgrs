//! Receipt check shared by timing and fuzz fixtures with certified expectations.

use hypertri::{TriangulationCertainty, TriangulationOutcome};

/// Extract the payload only after excluding an approximate terminal.
/// The policy remains permissive so a new fallback fails the fixture.
#[track_caller]
pub(crate) fn certified<T>(outcome: TriangulationOutcome<T>) -> T {
    assert_eq!(outcome.certainty, TriangulationCertainty::Certified);
    outcome.value
}
