//! Regenerate candidates for x² = r² with an inactive lower bound. The positive
//! root must survive exactly when it strictly exceeds that bound.
#![no_main]

#[path = "support/active_set_quadratic_regeneration.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 2]| workload::check(data));
