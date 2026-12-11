//! Join two affine cubics at retained parameters and vary their positive relative speed.
#![no_main]

#[path = "support/sketch_cubic_cubic_tangent.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 6]| workload::check(data));
