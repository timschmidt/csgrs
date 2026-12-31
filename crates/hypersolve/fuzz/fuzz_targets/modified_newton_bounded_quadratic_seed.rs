//! Exclude the lower of two distinct integer quadratic roots with a variable
//! bound. Check that preprocessing supplies the feasible seed before iteration.
//!
//! The adapter requires 6 bytes for `[i16; 3]`. The locked array decoder then replaces the
//! last element from the next two bytes in little-endian order, filling missing bytes with
//! zero.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [i16; 3]) -> ()`")]
#![no_main]

#[path = "support/modified_newton_bounded_quadratic_seed.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 3]| workload::check(data));
