//! Eliminate the second parameter of a translated parabola and a horizontal line
//! of positive integer height h. The expected first-parameter polynomial is t² − h.
#![no_main]

#[path = "support/curve_resultant.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 2]| workload::check(data));
