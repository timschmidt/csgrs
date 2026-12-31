//! Eliminate the second parameter of a translated parabola and a horizontal line
//! of positive integer height h. The expected first-parameter polynomial is t² − h.
//!
//! The adapter requires 4 bytes for `[i16; 2]`. The locked array decoder then replaces the
//! last element from the next two bytes in little-endian order, filling missing bytes with
//! zero.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [i16; 2]) -> ()`")]
#![no_main]

#[path = "support/curve_resultant.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 2]| workload::check(data));
