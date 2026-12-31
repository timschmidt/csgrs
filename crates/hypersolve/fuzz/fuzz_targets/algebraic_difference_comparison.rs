//! Compare positive square roots from a shared isolating interval under both
//! policies. Check the zero-round difference attempt, then require a certified
//! order within seven bisections per root.
//!
//! The adapter requires 2 bytes for `[u8; 2]`. The locked array decoder then replaces the
//! last element from the next byte, filling missing bytes with zero.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [u8; 2]) -> ()`")]
#![no_main]

#[path = "support/algebraic_difference_comparison.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [u8; 2]| workload::check(data));
