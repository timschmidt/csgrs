//! Combine x − y = offset with bounds that meet at one feasible pair. Check
//! that substitution seeds both variables and converges before iteration.
//!
//! The adapter requires 8 bytes for `[i16; 4]`. The locked array decoder then replaces the
//! last element from the next two bytes in little-endian order, filling missing bytes with
//! zero.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [i16; 4]) -> ()`")]
#![no_main]

#[path = "support/modified_newton_bounded_substitution_seed.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 4]| workload::check(data));
