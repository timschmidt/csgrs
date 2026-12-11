//! Compare endpoint jets of affine planar cubics, including matching constant controls.
#![no_main]

#[path = "support/sketch_cubic_cubic_c2.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 4]| workload::check(data));
