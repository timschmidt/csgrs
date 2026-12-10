//! Compare Jacobian construction, evaluation and predicate dispatch against the recorded policy runs.

#![cfg(all(
    feature = "expression-program",
    feature = "serde",
    feature = "dispatch-trace"
))]
/// Compile the derivative workload and collect its exact output and dispatch records.
#[path = "support/jacobian_trace.rs"]
mod trace;
/// Require the complete two-policy summary, including graph work, output fingerprints and dispatch counts.
#[test]
fn derivative_rules_preserve_baseline_outputs_receipts_and_all_dispatch_counts() {
    let (summary, _) = trace::snapshot();
    assert_eq!(summary, include_str!("support/jacobian_trace.txt"));
}
