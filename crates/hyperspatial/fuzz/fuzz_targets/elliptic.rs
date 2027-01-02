//! Exercise Carlson and Legendre elliptic integrals and their spatial consumers
//! using the first six input bytes. Ignore shorter inputs.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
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
