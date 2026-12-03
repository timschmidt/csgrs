//! Compare Hypersolve conic box receipts with exact extrema on each generated rectangle.
#![no_main]
/// Decode the same packets used by the retained conic regressions.
#[path = "../../../hypersolve/tests/support/conic_box.rs"]
mod oracle;
use libfuzzer_sys::fuzz_target;

fuzz_target!(|input: [u8; 11]| oracle::check(input));
