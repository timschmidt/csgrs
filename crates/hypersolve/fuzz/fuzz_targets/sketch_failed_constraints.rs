//! Attribute a failed point-distance equation to its sketch handle, using
//! integer squared displacement to distinguish satisfaction from exact failure.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [i16; 5]) -> ()`")]
#![no_main]

#[path = "support/sketch_failed_constraints.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 5]| workload::check(data));
