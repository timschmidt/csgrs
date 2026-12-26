//! Check the shared spherical transverse Mercator workflow selected by the first six bytes of each sufficiently long input.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]
use libfuzzer_sys::fuzz_target;
/// Positive scalar representatives selected by the leading byte pair.
#[path = "../../../hyperreal/tests/support/representations.rs"]
mod scalar_cases;
/// Projection, inverse and downstream composition assertions shared with the directed probe.
#[path = "../../dev/transverse_mercator.rs"]
mod transverse;
fuzz_target!(|data: &[u8]| {
    if let Some(bytes) = data.first_chunk::<6>() {
        transverse::exercise(*bytes).unwrap();
    }
});
