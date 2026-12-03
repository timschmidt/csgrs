//! Run the field observation example as a downstream test of retained noise enclosures.
#![cfg(feature = "taylor-noise")]
#[path = "../examples/taylor_noise.rs"]
mod consumer;
/// Require the example’s exact cancellation and subsequent Cartesian field image checks to pass.
#[test]
fn field_noise_observation_and_subsequent_image() {
    consumer::run().unwrap();
}
