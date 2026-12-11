//! Compare two positive right angles after XY projection with independent spatial heights.
#![no_main]

#[path = "support/sketch_projected_oriented_angle.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 8]| workload::check(data));
