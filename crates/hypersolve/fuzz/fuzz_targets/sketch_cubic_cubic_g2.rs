//! Check the exact tangent and zero-curvature proof rows of two regular affine cubics.
#![no_main]

#[path = "support/sketch_cubic_cubic_g2.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 4]| workload::check(data));
