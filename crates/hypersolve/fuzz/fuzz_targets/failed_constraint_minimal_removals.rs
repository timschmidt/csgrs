//! Hold one candidate fixed while three scalar equalities all miss it. Check
//! probe counts and the minimum clearing set with removal limits two and three.
//!
//! The adapter requires 8 bytes for `[i16; 4]`. The locked array decoder then replaces the
//! last element from the next two bytes in little-endian order, filling missing bytes with
//! zero.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [i16; 4]) -> ()`")]
#![no_main]

#[path = "support/failed_constraint_minimal_removals.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 4]| workload::check(data));
