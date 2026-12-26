//! Compare two positive right angles after XY projection with independent spatial heights.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [i16; 8]) -> ()`")]
#![no_main]

#[path = "support/sketch_projected_oriented_angle.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 8]| workload::check(data));
