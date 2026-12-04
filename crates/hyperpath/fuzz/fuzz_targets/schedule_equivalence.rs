//! Fuzz route caps, reversals and edited feed schedules with an independent integer oracle.
#![no_main]

/// Shared regression oracle that rejects inputs too short to encode a segment.
#[path = "../../tests/support/schedule_equivalence.rs"]
mod oracle;

libfuzzer_sys::fuzz_target!(|data: &[u8]| oracle::check(data));
