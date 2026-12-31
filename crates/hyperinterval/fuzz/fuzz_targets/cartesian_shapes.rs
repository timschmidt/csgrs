//! Feed raw bytes to the shared quarter-grid Cartesian oracle. For seven
//! rectangular shapes it checks wire edits, empty products and index failures.
//! Admitted products are replayed into the transposed action and compared with
//! independently rounded dot products. Empty input skips the case.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

#[path = "../../../hyperlattice-interval/tests/support/shape_oracle.rs"]
mod oracle;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    oracle::check(data);
});
