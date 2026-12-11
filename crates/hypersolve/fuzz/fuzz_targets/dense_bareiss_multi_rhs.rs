//! Construct two integer solutions of one nonsingular triangular system. Check
//! strict fraction-free elimination against both known solutions, their residual
//! replays, and the separate single-right-hand-side solves.
#![no_main]

#[path = "support/dense_bareiss_multi_rhs.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| workload::check(data));
