//! Exercise Jacobi epsilon and its spatial consumers using the first six input bytes. Ignore shorter inputs.

#![no_main]
use libfuzzer_sys::fuzz_target;
/// Shared equation, certainty and spatial composition checks.
#[path = "../../dev/jacobi_epsilon.rs"]
mod jacobi_epsilon;
/// Positive scalar representatives selected by the first two input bytes.
#[path = "../../../hyperreal/tests/support/representations.rs"]
mod scalar_cases;
fuzz_target!(|data: &[u8]| {
    if let Some(bytes) = data.first_chunk::<6>() {
        jacobi_epsilon::exercise(*bytes).unwrap();
    }
});
