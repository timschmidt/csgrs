//! Fuzz fixed-size Jacobian projection using the bounded polynomial oracle.
#![no_main]
/// Decode the input and compare the projected matrix with analytic partials.
#[path = "support/jacobian_matrix.rs"]
mod acceptance;
libfuzzer_sys::fuzz_target!(|data: &[u8]| acceptance::check(data));
