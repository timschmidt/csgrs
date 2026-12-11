//! Combine x − y = offset with bounds that meet at one feasible pair. Check
//! that substitution seeds both variables and converges before iteration.
#![no_main]

#[path = "support/modified_newton_bounded_substitution_seed.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 4]| workload::check(data));
