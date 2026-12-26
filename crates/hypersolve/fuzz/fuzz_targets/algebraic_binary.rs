//! Apply each binary arithmetic operation to selected positive square roots
//! with overlapping isolators. Inspect validity and witness representation on
//! completed transformations under the approximate-terminal policy.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [u8; 3]) -> ()`")]
#![no_main]

#[path = "support/algebraic_binary.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [u8; 3]| workload::check(data));
