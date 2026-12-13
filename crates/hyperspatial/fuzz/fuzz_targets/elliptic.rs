//! Exercise Carlson and Legendre elliptic integrals and its spatial consumers using the first six input bytes. Ignore shorter inputs.

#![no_main]
use libfuzzer_sys::fuzz_target;
/// Shared equation, certainty and spatial composition checks.
#[path = "../../dev/elliptic.rs"]
mod elliptic;
/// Positive scalar representatives selected by the first two input bytes.
#[path = "../../../hyperreal/tests/support/representations.rs"]
mod scalar_cases;
fuzz_target!(|data: &[u8]| {
    if let Some(bytes) = data.first_chunk::<6>() {
        elliptic::exercise(*bytes).unwrap();
    }
});
