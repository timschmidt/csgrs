//! Replay an affine planar cubic and an outgoing line with a positive multiple of its velocity.
//!
//! The adapter requires 12 bytes for `[i16; 6]`. The locked array decoder then replaces the
//! last element from the next two bytes in little-endian order, filling missing bytes with
//! zero.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [i16; 6]) -> ()`")]
#![no_main]

#[path = "support/sketch_cubic_line_tangent.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 6]| workload::check(data));
