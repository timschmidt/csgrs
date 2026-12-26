//! Compare positive square roots whose isolators coincide but whose radicands
//! are ordered. With refinement disabled, check every decided difference against
//! the integer ordering.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [u8; 2]) -> ()`")]
#![no_main]

#[path = "support/algebraic_difference_comparison.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [u8; 2]| workload::check(data));
