//! Replay the shipped tensor-range example as an integration test.
#![cfg(feature = "interval-ranges")]
#[path = "../examples/surface_ranges.rs"]
/// Example source shared with the standalone executable.
mod consumer;
/// Run all sixteen cells with the example’s shared structural and arithmetic budgets.
#[test]
fn actual_native_surface_range_consumer() {
    consumer::main().unwrap();
}
