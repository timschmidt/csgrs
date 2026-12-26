//! Fuzz route caps, reversals and edited feed schedules with an independent integer oracle.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

/// Shared regression oracle that rejects inputs too short to encode a segment.
#[path = "../../tests/support/schedule_equivalence.rs"]
mod oracle;

libfuzzer_sys::fuzz_target!(|data: &[u8]| oracle::check(data));
