//! Exercise 22 fixed Hyperreal representations and generated opaque graphs through Hypersolve.
#![no_main]

#[path = "support/hyperreal_representations.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| workload::check(data));
