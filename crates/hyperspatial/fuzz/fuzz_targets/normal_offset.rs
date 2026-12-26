//! Run the shared ellipsoid normal-offset workflow on the first six bytes of each sufficiently long fuzz input.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

use libfuzzer_sys::fuzz_target;

/// Shared positive certificate examples selected by the first two input bytes.
#[path = "../../../hyperreal/tests/support/representations.rs"]
mod scalar_cases;

/// Exercise the same numerical and evidence assertions as the isolated native probe.
#[path = "../../dev/normal_offset.rs"]
mod normal_offset;

fuzz_target!(|data: &[u8]| {
    if let Some(bytes) = data.first_chunk::<6>() {
        normal_offset::exercise(*bytes).unwrap();
    }
});
