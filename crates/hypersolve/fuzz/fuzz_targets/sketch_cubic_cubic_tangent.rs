//! Join two affine cubics at retained parameters and vary their positive relative speed.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [i16; 6]) -> ()`")]
#![no_main]

#[path = "support/sketch_cubic_cubic_tangent.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 6]| workload::check(data));
