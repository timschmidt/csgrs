//! Regenerate candidates for x² = r² with an inactive lower bound. The positive
//! root must survive exactly when it strictly exceeds that bound.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [i16; 2]) -> ()`")]
#![no_main]

#[path = "support/active_set_quadratic_regeneration.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 2]| workload::check(data));
