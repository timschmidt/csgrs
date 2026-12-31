//! Check the exact quotient or a zero denominator at an integer point.
//! Verify the selected positive image of √2 under a separate rational map.
//!
//! The adapter requires 10 bytes for `[i16; 5]`. The locked array decoder then replaces the
//! last element from the next two bytes in little-endian order, filling missing bytes with
//! zero.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [i16; 5]) -> ()`")]
#![no_main]

#[path = "../../tests/support/represented_roots.rs"]
mod represented_roots;
#[path = "support/algebraic_rational_image.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 5]| workload::check(data));
