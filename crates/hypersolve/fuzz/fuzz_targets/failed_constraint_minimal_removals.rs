//! Hold one candidate fixed while three scalar equalities all miss it. Check
//! probe counts and the minimum clearing set with removal limits two and three.
#![no_main]

#[path = "support/failed_constraint_minimal_removals.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 4]| workload::check(data));
