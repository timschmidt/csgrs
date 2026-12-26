//! Use the first six bytes to select an inverse-isometric fixture. Ignore shorter inputs.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

use libfuzzer_sys::fuzz_target;

/// Run the same strict equation and frame checks as the directed probe.
#[path = "../../dev/inverse_isometric.rs"]
mod inverse_isometric;
/// Positive represented scalars available to the generator.
#[path = "../../../hyperreal/tests/support/representations.rs"]
mod scalar_cases;

fuzz_target!(|data: &[u8]| {
    if let Some(bytes) = data.first_chunk::<6>() {
        inverse_isometric::exercise(*bytes).unwrap();
    }
});
