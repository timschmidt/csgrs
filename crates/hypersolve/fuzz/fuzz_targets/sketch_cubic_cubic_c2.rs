//! Compare endpoint jets of affine planar cubics, including matching constant controls.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [i16; 4]) -> ()`")]
#![no_main]

#[path = "support/sketch_cubic_cubic_c2.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 4]| workload::check(data));
