//! Check translated square arrangements across all eight Hyperreal structural kinds.

#![no_main]

#[path = "../../tests/support/hyperreal_representations.rs"]
mod oracle;

libfuzzer_sys::fuzz_target!(|data: &[u8]| oracle::check(data));
