//! Apply each binary arithmetic operation to selected positive square roots
//! with overlapping isolators. Inspect validity and witness representation on
//! completed transformations under the approximate-terminal policy.
#![no_main]

#[path = "support/algebraic_binary.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [u8; 3]| workload::check(data));
