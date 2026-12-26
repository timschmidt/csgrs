//! Generate a two-row triangular system with positive diagonal, split the
//! second pivot across duplicate terms, and check its fraction-free pivot
//! and exact solution against integer arithmetic.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [i16; 6]) -> ()`")]
#![no_main]

#[path = "support/sparse_pattern_preserving_bareiss.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 6]| workload::check(data));
