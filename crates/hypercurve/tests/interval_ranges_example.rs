//! Exercise the shipped range example with its exact per-cell expectations.
#![cfg(feature = "interval-ranges")]
/// Compile the shipped dyadic enclosure example as the integration-test consumer.
#[path = "../examples/interval_ranges.rs"]
mod consumer;
/// Run the same four-cell query used by the example binary.
#[test]
fn actual_native_curve_consumer() {
    consumer::main().unwrap();
}
