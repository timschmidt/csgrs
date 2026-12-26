//! Compare Hypersolve conic box receipts with exact extrema on each generated rectangle.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(input: [u8; 11]) -> ()`")]
#![no_main]
/// Decode the same packets used by the retained conic regressions.
#[path = "../../../hypersolve/tests/support/conic_box.rs"]
mod oracle;
use libfuzzer_sys::fuzz_target;

fuzz_target!(|input: [u8; 11]| oracle::check(input));
