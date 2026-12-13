//! Run the shared ellipsoid normal-offset workflow on the first six bytes of each sufficiently long fuzz input.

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
