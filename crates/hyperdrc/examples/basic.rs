//! Demonstrate coverage accounting with an infallible adapter and no board input.

use hyperdrc::{Check, CheckExecutionStatus, CheckRunDisposition, ReadinessRunner};

/// Record one executed check without findings and one inapplicable check.
/// Both have a disposition, so coverage is complete for this two-check plan.
fn main() {
    let runner = ReadinessRunner::new([Check::StackupReadiness, Check::TestpointCoverageReadiness]);
    let mut findings = Vec::new();
    let coverage = runner
        .run(&mut findings, |check, _| {
            Ok::<_, std::convert::Infallible>(match check {
                Check::StackupReadiness => CheckRunDisposition::Executed,
                _ => {
                    CheckRunDisposition::NotApplicable("design declares no testpoint intent".into())
                }
            })
        })
        .expect("infallible readiness adapter");

    assert!(coverage.is_complete());
    assert_eq!(coverage.checks[0].status, CheckExecutionStatus::Passed);
    assert_eq!(
        coverage.checks[1].status,
        CheckExecutionStatus::NotApplicable
    );
}
