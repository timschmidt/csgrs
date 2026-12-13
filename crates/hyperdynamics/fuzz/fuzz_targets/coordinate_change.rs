//! Exercise the coordinate-change oracle on the first eight bytes of each sufficiently long input.
#![no_main]

/// Shared deterministic checks for a translated shear, its inverse and field evolution.
#[path = "../../tests/support/coordinate_change.rs"]
mod oracle;

use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: &[u8]| {
    if let Some(bytes) = data.first_chunk() {
        oracle::check(*bytes);
    }
});
