//! Replay an affine planar cubic and an outgoing line with a positive multiple of its velocity.
#![no_main]

#[path = "support/sketch_cubic_line_tangent.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 6]| workload::check(data));
